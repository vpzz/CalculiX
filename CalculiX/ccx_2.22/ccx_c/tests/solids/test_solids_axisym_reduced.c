#include "test_solids_common.h"

/*
 * 检查轴对称减缩积分单元的沙漏刚度、环向沙漏项和节点外推。
 * 覆盖 CAX4R 的单点积分沙漏稳定（含环向 u_r/r 项和 2*pi*r 测度）、
 * CAX8R 不设置沙漏项以及 CAX8R 的四点双线性外推和 CAX4R 常值外推。
 */
void test_axisym_reduced_hourglass_and_extrapolation(void)
{
    static const double distorted_quad[4][3] = {
        {1.0, 0.0, 0.0}, {2.25, 0.1, 0.0},
        {2.05, 1.15, 0.0}, {0.85, 0.95, 0.0}
    };
    static const double quad8_natural[8][3] = {
        {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0},
        {-1.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}
    };
    CcxMaterial material;
    CcxSolidGeometry geometry;
    CcxSolidGeometry distorted;
    CcxError error;
    const CcxQuadratureRule *rule;
    double h[16 * 16];
    double h2[16 * 16];
    double disp[16];
    double energy_radial;
    double energy_axial;
    double energy_scaled;
    double residual;
    double max_entry;
    double max_asym;
    double point_values[4 * 2];
    double nodal_values[8 * 2];
    int dof_count;
    int node;
    int i;
    int j;
    int status;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    ccx_error_init(&error);

    /* CAX4R 沙漏刚度对称、非零，并对物理线性场和刚体平移无作用。 */
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX4R, 1.0, 1.0,
                                         &geometry) == CCX_OK,
                  "CAX4R 轴对称几何创建失败");
    dof_count = geometry.node_count * geometry.dof_per_node;
    memset(h, 0, sizeof(h));
    status = ccx_solid_hourglass_stiffness(&geometry, &material, h, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_entry = 0.0;
    max_asym = 0.0;
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = h[i * dof_count + j];
            if (fabs(value) > max_entry) {
                max_entry = fabs(value);
            }
            if (fabs(value - h[j * dof_count + i]) > max_asym) {
                max_asym = fabs(value - h[j * dof_count + i]);
            }
        }
    }
    SOLID_CHECK(max_entry > 1.0e-8, "CAX4R 沙漏刚度应为非零");
    SOLID_CHECK(max_asym <= 1.0e-12 * max_entry,
                "CAX4R 沙漏刚度应保持对称");
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        double r = geometry.node_coordinates[node][0];
        double z = geometry.node_coordinates[node][1];
        disp[node * 2] = 0.002 * r + 0.0004 * z;
        disp[node * 2 + 1] = -0.0005 * r + 0.001 * z;
    }
    residual = max_matrix_vector_product(h, disp, dof_count);
    SOLID_CHECK(residual <= 1.0e-10 * max_entry,
                "CAX4R 沙漏刚度不应对常应变线性场产生节点力");
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        disp[node * 2] = 1.0;
    }
    residual = max_matrix_vector_product(h, disp, dof_count);
    SOLID_CHECK(residual <= 1.0e-10 * max_entry,
                "CAX4R 沙漏刚度不应对常径向位移产生节点力");
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        disp[node * 2 + 1] = 1.0;
    }
    residual = max_matrix_vector_product(h, disp, dof_count);
    SOLID_CHECK(residual <= 1.0e-10 * max_entry,
                "CAX4R 沙漏刚度不应对轴向刚体平移产生节点力");

    /* 交替沙漏位移：径向能量必须大于轴向能量，以确认环向 u_r/r 项参与。 */
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        disp[node * 2] = (node % 2 == 0) ? 1.0 : -1.0;
    }
    energy_radial = 0.0;
    for (i = 0; i < dof_count; ++i) {
        residual = 0.0;
        for (j = 0; j < dof_count; ++j) {
            residual += h[i * dof_count + j] * disp[j];
        }
        energy_radial += disp[i] * residual;
    }
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        disp[node * 2 + 1] = (node % 2 == 0) ? 1.0 : -1.0;
    }
    energy_axial = 0.0;
    for (i = 0; i < dof_count; ++i) {
        residual = 0.0;
        for (j = 0; j < dof_count; ++j) {
            residual += h[i * dof_count + j] * disp[j];
        }
        energy_axial += disp[i] * residual;
    }
    SOLID_CHECK(energy_radial > 0.0 && energy_axial > 0.0,
                "CAX4R 径向和轴向沙漏模态应具有正稳定能量");
    SOLID_CHECK(energy_radial > energy_axial,
                "CAX4R 径向沙漏能量应包含环向 u_r/r 贡献");

    /* 沙漏刚度随剪切模量线性缩放。 */
    {
        CcxMaterial doubled = material;
        doubled.young = 2000.0;
        status = ccx_solid_hourglass_stiffness(&geometry, &doubled, h2,
                                               &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(disp, 0, sizeof(disp));
        for (node = 0; node < geometry.node_count; ++node) {
            disp[node * 2] = (node % 2 == 0) ? 1.0 : -1.0;
        }
        energy_scaled = 0.0;
        for (i = 0; i < dof_count; ++i) {
            residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += h2[i * dof_count + j] * disp[j];
            }
            energy_scaled += disp[i] * residual;
        }
        SOLID_CHECK(fabs(energy_scaled - 2.0 * energy_radial) <=
                        1.0e-10 * fabs(energy_scaled),
                    "CAX4R 沙漏刚度应随剪切模量成比例缩放");
    }

    /* 畸变轴对称几何上的沙漏刚度仍对称并对线性场无作用。 */
    status = ccx_solid_geometry_init(
        CCX_ELEMENT_CAX4R, (const double (*)[3])distorted_quad, 4, 1.0,
        &distorted, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(h, 0, sizeof(h));
    status = ccx_solid_hourglass_stiffness(&distorted, &material, h, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_entry = 0.0;
    max_asym = 0.0;
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = h[i * dof_count + j];
            if (fabs(value) > max_entry) {
                max_entry = fabs(value);
            }
            if (fabs(value - h[j * dof_count + i]) > max_asym) {
                max_asym = fabs(value - h[j * dof_count + i]);
            }
        }
    }
    SOLID_CHECK(max_entry > 1.0e-8, "畸变 CAX4R 沙漏刚度应为非零");
    SOLID_CHECK(max_asym <= 1.0e-12 * max_entry,
                "畸变 CAX4R 沙漏刚度应保持对称");
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < distorted.node_count; ++node) {
        double r = distorted.node_coordinates[node][0];
        double z = distorted.node_coordinates[node][1];
        disp[node * 2] = 0.002 * r + 0.0007 * z;
        disp[node * 2 + 1] = -0.0005 * r + 0.001 * z;
    }
    residual = max_matrix_vector_product(h, disp, dof_count);
    SOLID_CHECK(residual <= 1.0e-10 * max_entry,
                "畸变 CAX4R 沙漏刚度不应对线性场产生节点力");

    /* CAX8R 不设置沙漏刚度。 */
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX8R, 1.0, 1.0,
                                         &geometry) == CCX_OK,
                  "CAX8R 轴对称几何创建失败");
    dof_count = geometry.node_count * geometry.dof_per_node;
    memset(h, 0, sizeof(h));
    status = ccx_solid_hourglass_stiffness(&geometry, &material, h, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_entry = 0.0;
    for (i = 0; i < dof_count * dof_count; ++i) {
        if (fabs(h[i]) > max_entry) {
            max_entry = fabs(h[i]);
        }
    }
    SOLID_CHECK(max_entry == 0.0, "CAX8R 不应设置沙漏稳定刚度");

    /* CAX8R 的 4 个 2x2 积分点结果用双线性基外推到 8 个节点。 */
    rule = ccx_solid_quadrature(CCX_ELEMENT_CAX8R);
    SOLID_REQUIRE(rule != NULL && rule->point_count == 4,
                  "CAX8R 应使用 4 个减缩积分点");
    for (i = 0; i < 4; ++i) {
        double r = rule->points[i].natural[0];
        double s = rule->points[i].natural[1];
        point_values[i * 2] = 2.0 + 3.0 * r - 1.5 * s;
        point_values[i * 2 + 1] = -1.0 + 0.5 * r + 2.0 * s;
    }
    memset(nodal_values, 0, sizeof(nodal_values));
    status = ccx_solid_extrapolate_to_nodes(&geometry, point_values, 4,
                                            nodal_values, 2, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 8; ++node) {
        double r = quad8_natural[node][0];
        double s = quad8_natural[node][1];
        SOLID_CHECK(fabs(nodal_values[node * 2] -
                         (2.0 + 3.0 * r - 1.5 * s)) < 1.0e-12 &&
                        fabs(nodal_values[node * 2 + 1] -
                             (-1.0 + 0.5 * r + 2.0 * s)) < 1.0e-12,
                    "CAX8R 双线性场节点外推结果错误");
    }
    for (i = 0; i < 4; ++i) {
        point_values[i * 2] = 5.0;
        point_values[i * 2 + 1] = -3.0;
    }
    memset(nodal_values, 0, sizeof(nodal_values));
    status = ccx_solid_extrapolate_to_nodes(&geometry, point_values, 4,
                                            nodal_values, 2, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 8; ++node) {
        SOLID_CHECK(fabs(nodal_values[node * 2] - 5.0) < 1.0e-12 &&
                        fabs(nodal_values[node * 2 + 1] + 3.0) < 1.0e-12,
                    "CAX8R 常数场节点外推结果错误");
    }

    /* CAX4R 单点积分结果常值外推到节点。 */
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX4R, 1.0, 1.0,
                                         &geometry) == CCX_OK,
                  "CAX4R 轴对称几何创建失败");
    point_values[0] = 7.5;
    point_values[1] = -2.5;
    memset(nodal_values, 0, sizeof(nodal_values));
    status = ccx_solid_extrapolate_to_nodes(&geometry, point_values, 1,
                                            nodal_values, 2, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 4; ++node) {
        SOLID_CHECK(fabs(nodal_values[node * 2] - 7.5) < 1.0e-12 &&
                        fabs(nodal_values[node * 2 + 1] + 2.5) < 1.0e-12,
                    "CAX4R 单点常值外推结果错误");
    }
}

/*
 * 检查 CAX4R/CAX8R 的截面厚度行规则、非零指定位移和位移/应力解析结果。
 * 几何为 r∈[1,2]、z∈[0,1]，径向全约束，底边轴向固定，顶边轴向指定 0.01。
 * 均匀轴向应变下方应力为 σ_rr=σ_θθ=λ*ε、σ_zz=(λ+2μ)*ε。
 */
void test_axisym_section_and_prescribed_displacement(void)
{
    static const CcxElementType types[2] = {
        CCX_ELEMENT_CAX4R, CCX_ELEMENT_CAX8R
    };
    size_t type_index;
    CcxMaterial material;
    double lambda;
    double mu;

    memset(&material, 0, sizeof(material));
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    lambda = material.young * material.poisson /
             ((1.0 + material.poisson) * (1.0 - 2.0 * material.poisson));
    mu = material.young / (2.0 * (1.0 + material.poisson));

    check_axisym_section_input("cax4r_section_none.inp", CCX_ELEMENT_CAX4R,
                               "", 1);
    check_axisym_section_input("cax4r_section_one.inp", CCX_ELEMENT_CAX4R,
                               "1.57d0\n", 1);
    check_axisym_section_input("cax8r_section_none.inp", CCX_ELEMENT_CAX8R,
                               "", 1);
    check_axisym_section_input("cax8r_section_one.inp", CCX_ELEMENT_CAX8R,
                               "1.57d0\n", 1);
    check_axisym_section_input("cax4r_section_two.inp", CCX_ELEMENT_CAX4R,
                               "1.0\n2.0\n", 0);
    check_axisym_section_input("cax4r_section_negative.inp",
                               CCX_ELEMENT_CAX4R, "-1.0\n", 0);
    check_axisym_section_input("cax8r_section_zero.inp", CCX_ELEMENT_CAX8R,
                               "0.0\n", 0);

    for (type_index = 0; type_index < 2; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        char text[4096];
        char bottom[128];
        char top[128];
        size_t position = 0;
        size_t bottom_position = 0;
        size_t top_position = 0;
        int first_bottom = 1;
        int first_top = 1;
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        double strain = 0.01;
        double expected_stress[6];
        int node;
        int point;
        int component;
        int status;

        expected_stress[0] = lambda * strain;
        expected_stress[1] = (lambda + 2.0 * mu) * strain;
        expected_stress[2] = lambda * strain;
        expected_stress[3] = 0.0;
        expected_stress[4] = 0.0;
        expected_stress[5] = 0.0;
        position += (size_t)snprintf(text + position,
                                     sizeof(text) - position,
                                     "*NODE,NSET=NALL\n");
        for (node = 0; node < info->node_count; ++node) {
            double r = 1.0 + quad_unit_coords[node][0];
            double z = quad_unit_coords[node][1];
            position += (size_t)snprintf(
                text + position, sizeof(text) - position,
                "%d,%.17g,%.17g,0.0\n", node + 1, r, z);
            if (z == 0.0) {
                bottom_position += (size_t)snprintf(
                    bottom + bottom_position,
                    sizeof(bottom) - bottom_position, "%s%d",
                    first_bottom ? "" : ",", node + 1);
                first_bottom = 0;
            } else if (z == 1.0) {
                top_position += (size_t)snprintf(
                    top + top_position, sizeof(top) - top_position, "%s%d",
                    first_top ? "" : ",", node + 1);
                first_top = 0;
            }
        }
        position += (size_t)snprintf(
            text + position, sizeof(text) - position,
            "*ELEMENT,TYPE=%s,ELSET=EALL\n1", info->name);
        for (node = 0; node < info->node_count; ++node) {
            position += (size_t)snprintf(
                text + position, sizeof(text) - position, ",%d", node + 1);
        }
        position += (size_t)snprintf(
            text + position, sizeof(text) - position,
            "\n*NSET,NSET=NBOT\n%s\n*NSET,NSET=NTOP\n%s\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
            "*BOUNDARY\nNALL,1,1\nNBOT,2,2\nNTOP,2,2,0.01\n"
            "*STEP\n*STATIC\n*NODE PRINT,NSET=NALL\nU\n"
            "*EL PRINT,ELSET=EALL\nS\n*END STEP\n",
            bottom, top);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case(type == CCX_ELEMENT_CAX4R
                                      ? "cax4r_prescribed.inp"
                                      : "cax8r_prescribed.inp",
                                  text, &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < model.node_count; ++node) {
            SOLID_CHECK(fabs(result.displacements[node * 3]) < 1.0e-12,
                        "轴对称径向全约束位移应为零");
            SOLID_CHECK(fabs(result.displacements[node * 3 + 1] -
                             strain * model.nodes[node].xyz[1]) < 1.0e-11,
                        "轴对称非零指定位移下轴向位移应为线性场");
        }
        for (point = 0; point < info->integration_point_count; ++point) {
            ccx_int offset = result.element_ip_offset[0];
            for (component = 0; component < 6; ++component) {
                SOLID_CHECK(
                    fabs(result.element_stress[
                             ((size_t)offset + (size_t)point) * 6 +
                             (size_t)component] -
                         expected_stress[component]) < 1.0e-7,
                    "轴对称非零指定位移下单元应力错误");
            }
        }
        SOLID_CHECK(result.max_free_residual < 1.0e-8,
                    "轴对称非零指定位移自由残差过大");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查轴对称减缩单元的质量、体力和热载荷积分规则。
 * 畸变几何上 CAX4R 的质量/体力须使用 2x2 完全积分，CAX8R 须使用 3x3
 * 完全积分；热载荷须与减缩刚度使用相同积分规则并满足自由热膨胀平衡。
 */
void test_axisym_reduced_load_quadrature(void)
{
    static const double distorted_quad4[4][3] = {
        {1.0, 0.0, 0.0}, {2.25, 0.1, 0.0},
        {2.05, 1.15, 0.0}, {0.85, 0.95, 0.0}
    };
    static const double distorted_quad8[8][3] = {
        {1.0, 0.0, 0.0}, {2.25, 0.1, 0.0}, {2.05, 1.15, 0.0},
        {0.85, 0.95, 0.0}, {1.645, 0.02, 0.0}, {2.19, 0.645, 0.0},
        {1.44, 1.08, 0.0}, {0.895, 0.465, 0.0}
    };
    static const double gauss1 = 0.57735026918962576451;
    static const double gauss3 = 0.77459666924148337704;
    static const double weight3[3] = {
        5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0
    };
    CcxElementType types[2] = {
        CCX_ELEMENT_CAX4R, CCX_ELEMENT_CAX8R
    };
    const double (*coords[2])[3] = {
        distorted_quad4, distorted_quad8
    };
    CcxMaterial material;
    size_t type_index;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    material.density = 2.5;
    material.density_defined = 1;
    material.expansion = 2.0e-5;
    material.expansion_defined = 1;

    for (type_index = 0; type_index < 2; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        CcxSolidGeometry geometry;
        CcxSolidShape shape;
        CcxError error;
        double *mass;
        double *stiffness;
        double load[CCX_MAX_ELEMENT_DOFS];
        double thermal[CCX_MAX_ELEMENT_DOFS];
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double internal[CCX_MAX_ELEMENT_DOFS];
        double nodal_temperature[CCX_MAX_ELEMENT_NODES];
        double volume = 0.0;
        double radial_moment = 0.0;
        double mass_sum = 0.0;
        double body_sum;
        double centrif_sum;
        double max_diff = 0.0;
        double max_value = 0.0;
        double expected;
        double point_radius;
        double weight;
        double natural_r;
        double natural_s;
        double rule_weight;
        double acceleration[3] = {1.0, 0.0, 0.0};
        double center[3] = {0.0, 0.0, 0.0};
        double axis[3] = {0.0, 1.0, 0.0};
        double density = material.density;
        double omega_squared = 3.0;
        double temperature_change = 10.0;
        double alpha = material.expansion;
        int dof_count;
        int grid_count;
        int grid_i;
        int grid_j;
        int node;
        int i;
        int j;
        int status;

        ccx_error_init(&error);
        status = ccx_solid_geometry_init(
            type, coords[type_index], info->node_count, 1.0, &geometry,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = info->node_count * 2;
        grid_count = (type == CCX_ELEMENT_CAX4R) ? 2 : 3;
        for (grid_i = 0; grid_i < grid_count; ++grid_i) {
            for (grid_j = 0; grid_j < grid_count; ++grid_j) {
                if (grid_count == 2) {
                    natural_r = (grid_i == 0) ? -gauss1 : gauss1;
                    natural_s = (grid_j == 0) ? -gauss1 : gauss1;
                    rule_weight = 1.0;
                } else {
                    static const double location[3] = {
                        -gauss3, 0.0, gauss3
                    };
                    natural_r = location[grid_i];
                    natural_s = location[grid_j];
                    rule_weight = weight3[grid_i] * weight3[grid_j];
                }
                {
                    CcxQuadraturePoint point;
                    point.natural[0] = natural_r;
                    point.natural[1] = natural_s;
                    point.natural[2] = 0.0;
                    point.weight = rule_weight;
                    status = ccx_solid_shape_evaluate(&geometry, &point,
                                                      &shape, &error);
                    SOLID_REQUIRE(status == CCX_OK, error.message);
                }
                point_radius = 0.0;
                for (node = 0; node < info->node_count; ++node) {
                    point_radius += shape.shape[node] *
                                    geometry.node_coordinates[node][0];
                }
                weight = rule_weight * shape.jacobian_det * 2.0 *
                         solid_test_pi * point_radius;
                volume += weight;
                radial_moment += weight * point_radius;
            }
        }
        mass = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                sizeof(*mass));
        stiffness = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*stiffness));
        SOLID_REQUIRE(mass != NULL && stiffness != NULL,
                      "分配轴对称减缩载荷测试矩阵失败");
        status = ccx_solid_mass(&geometry, &material, mass, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < info->node_count; ++i) {
            for (j = 0; j < info->node_count; ++j) {
                mass_sum += mass[(i * 2) * dof_count + (j * 2)];
            }
        }
        expected = density * volume;
        SOLID_CHECK(fabs(mass_sum - expected) <= 1.0e-11 * fabs(expected),
                    "轴对称减缩单元质量总量未按完全积分规则计算");

        status = ccx_solid_body_load(&geometry, density, acceleration, load,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        body_sum = 0.0;
        for (node = 0; node < info->node_count; ++node) {
            body_sum += load[node * 2];
        }
        expected = density * volume * acceleration[0];
        SOLID_CHECK(fabs(body_sum - expected) <= 1.0e-11 * fabs(expected),
                    "轴对称减缩单元重力体力未按完全积分规则计算");

        status = ccx_solid_centrifugal_load(
            &geometry, density, omega_squared, center, axis, load, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        centrif_sum = 0.0;
        for (node = 0; node < info->node_count; ++node) {
            centrif_sum += load[node * 2];
        }
        expected = density * omega_squared * radial_moment;
        SOLID_CHECK(fabs(centrif_sum - expected) <=
                        1.0e-11 * fabs(expected),
                    "轴对称减缩单元离心体力未按完全积分规则计算");

        /* 自由热膨胀线性位移场下内部力应等于热载荷，确认积分规则一致。 */
        for (node = 0; node < info->node_count; ++node) {
            nodal_temperature[node] = temperature_change;
            displacement[node * 2] =
                alpha * temperature_change *
                geometry.node_coordinates[node][0];
            displacement[node * 2 + 1] =
                alpha * temperature_change *
                geometry.node_coordinates[node][1];
        }
        status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_thermal_load(&geometry, &material,
                                        nodal_temperature, thermal, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            internal[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                internal[i] += stiffness[i * dof_count + j] *
                               displacement[j];
            }
        }
        for (i = 0; i < dof_count; ++i) {
            if (fabs(internal[i] - thermal[i]) > max_diff) {
                max_diff = fabs(internal[i] - thermal[i]);
            }
            if (fabs(thermal[i]) > max_value) {
                max_value = fabs(thermal[i]);
            }
        }
        SOLID_CHECK(max_value > 1.0e-8,
                    "轴对称减缩单元热载荷不应为零");
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "轴对称减缩单元热载荷未与减缩刚度积分规则一致");
        free(mass);
        free(stiffness);
    }
}

/*
 * 运行全部实体单元与载荷测试并汇总结果。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，存在失败返回 1。
 */
/*
 * 检查 C3D8 实体与 MASS 点质量单元组合的重力载荷、反力平衡和积分点布局。
 */
void test_mass_solid_input(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EC\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,7\n"
        "*ELSET,ELSET=EALL\n1,2\n"
        "*NSET,NSET=LEFT\n1,4,5,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\nLEFT,1,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,GRAV,10,1,0,0\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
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
    status = parse_solid_case("mass_solid_gravity.inp", input, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum[0] += result.reactions[i * 3];
        reaction_sum[1] += result.reactions[i * 3 + 1];
        reaction_sum[2] += result.reactions[i * 3 + 2];
    }
    SOLID_CHECK(fabs(reaction_sum[0] + 20.0) < 1.0e-7 &&
                    fabs(reaction_sum[1]) < 1.0e-8 &&
                    fabs(reaction_sum[2]) < 1.0e-8,
                "实体上的 MASS 重力总反力应等于 -m*g");
    SOLID_CHECK(result.displacements[6 * 3] > 0.0,
                "MASS 节点应沿重力方向平动");
    SOLID_CHECK(result.element_ip_count[0] == 8 &&
                    result.element_ip_count[1] == 0 &&
                    result.element_ip_offset[0] == 0 &&
                    result.element_ip_offset[1] == 8 &&
                    result.element_ip_offset[2] == 8,
                "MASS 单元不应占用积分点结果块");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "实体与 MASS 组合自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

