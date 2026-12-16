#include "test_structures_common.h"
#include "membrane.h"

/*
 * 运行一个单轴拉伸薄膜解析算例并检查位移、反力、积分点与节点应力应变。
 * name：测试文件前缀；text：完整输入文本；expected_ip：每个单元积分点数；
 * node_count：参与位移检查的节点数；xcoords、ycoords：节点参考坐标。
 * 展开为宏调用以复用检查计数。
 */
static void membrane_check_uniaxial(const char *name, const char *text,
                                    int expected_ip, int node_count,
                                    const double *xcoords,
                                    const double *ycoords)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    double max_stress_error = 0.0;
    double max_strain_error = 0.0;
    int status;
    int i;
    int ip;
    int count;

    status = run_structure_case(name, text, &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < node_count; ++i) {
        STRUCT_CHECK(fabs(result.displacements[i * 3] - xcoords[i]) < 1.0e-7,
                     "薄膜单轴拉伸 x 位移应等于 εxx*x");
        STRUCT_CHECK(fabs(result.displacements[i * 3 + 1] +
                          0.3 * ycoords[i]) < 1.0e-7,
                     "薄膜单轴拉伸 y 位移应满足泊松收缩");
        STRUCT_CHECK(fabs(result.displacements[i * 3 + 2]) < 1.0e-12,
                     "薄膜单轴拉伸面外位移应为零");
    }
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 100.0) < 1.0e-5,
                 "左端 x 反力合力应平衡总载荷 -100");
    for (i = 0; i < model.element_count; ++i) {
        STRUCT_CHECK(result.element_ip_count[i] == expected_ip,
                     "薄膜单元积分点数应与类型一致");
        count = result.element_ip_count[i];
        for (ip = 0; ip < count; ++ip) {
            size_t offset = (size_t)(result.element_ip_offset[i] + ip) * 6;
            max_stress_error = fmax(max_stress_error,
                fabs(result.element_stress[offset] - 1000.0));
            max_stress_error = fmax(max_stress_error,
                fabs(result.element_stress[offset + 1]));
            max_stress_error = fmax(max_stress_error,
                fabs(result.element_stress[offset + 3]));
            max_strain_error = fmax(max_strain_error,
                fabs(result.element_strain[offset] - 1.0));
            max_strain_error = fmax(max_strain_error,
                fabs(result.element_strain[offset + 1] + 0.3));
        }
    }
    STRUCT_CHECK(max_stress_error < 1.0e-5,
                 "薄膜积分点应力应满足解析 σxx=E*ε=1000、σyy=σxy=0");
    STRUCT_CHECK(max_strain_error < 1.0e-7,
                 "薄膜积分点应变应满足 εxx=1、εyy=-ν");
    STRUCT_CHECK(fabs(result.nodal_stress[0] - 1000.0) < 1.0e-5 &&
                     fabs(result.nodal_stress[1]) < 1.0e-5,
                 "薄膜节点平均应力应等于解析应力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 M3D3/M3D4/M3D8 单轴拉伸解析解，以及倾斜 45° 平面 prescribe 位移
 * 下的应力/应变旋转、自由/约束热膨胀、重力/离心反力与一致质量矩阵性质。
 * 无参数、无返回值；检查结果计入 structures 测试计数。
 */
void test_membrane_structures(void)
{
    static const double xq[4] = {0.0, 1.0, 1.0, 0.0};
    static const double yq[4] = {0.0, 0.0, 1.0, 1.0};
    static const double x8[8] = {0.0, 1.0, 1.0, 0.0, 0.5, 1.0, 0.5, 0.0};
    static const double y8[8] = {0.0, 0.0, 1.0, 1.0, 0.0, 0.5, 1.0, 0.5};
    static const char *const base_nodes =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*EXPANSION\n1.e-5\n";
    static const char *const quad_mesh =
        "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const tri_mesh =
        "*ELEMENT,TYPE=M3D3,ELSET=EALL\n1,1,2,3\n2,1,3,4\n";
    static const char *const quad8_mesh =
        "*ELEMENT,TYPE=M3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const quad8_nodes =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n";
    static const char *const quad_section =
        "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nNALL,3,3\nLEFT,1,1\n1,2,2\n"
        "*STEP\n*STATIC\n";
    static const char *const quad_left = "*NSET,NSET=LEFT\n1,4\n";
    static const char *const quad8_left = "*NSET,NSET=LEFT\n1,4,8\n";
    static const char *const tri_left = "*NSET,NSET=LEFT\n1,4\n";
    static const char *const load_linear =
        "*CLOAD\n2,1,50.\n3,1,50.\n";
    static const char *const load_quad8 =
        "*CLOAD\n2,1,16.666666666666668\n6,1,66.66666666666667\n"
        "3,1,16.666666666666668\n";
    static const char *const step_tail = "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double c = sqrt(0.5);
    double thermal = 2.0e-3;
    double lat = -0.3 * thermal;
    double bc_values[4][3];
    int i;
    int status;

    snprintf(text, sizeof(text), "%s%s%s%s%s%s", base_nodes, quad_mesh,
             quad_left, quad_section, load_linear, step_tail);
    membrane_check_uniaxial("membrane_quad4_tension.inp", text, 4, 4,
                            xq, yq);
    snprintf(text, sizeof(text), "%s%s%s%s%s%s", base_nodes, tri_mesh,
             tri_left, quad_section, load_linear, step_tail);
    membrane_check_uniaxial("membrane_tri3_tension.inp", text, 1, 4,
                            xq, yq);
    snprintf(text, sizeof(text), "%s%s%s%s%s%s%s", quad8_nodes,
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*EXPANSION\n1.e-5\n",
             quad8_mesh, quad8_left, quad_section, load_quad8, step_tail);
    membrane_check_uniaxial("membrane_quad8_tension.inp", text, 9, 8,
                            x8, y8);

    /* 45° 倾斜平面全指定位移均匀应变测试。 */
    {
        double e1x = c;
        double e1y = c;
        double e2x = -c;
        double e2y = c;
        double xy[4][2] = {{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}};
        char bc[1024];
        size_t used = 0;

        for (i = 0; i < 4; ++i) {
            double ulx = thermal * xy[i][0];
            double uly = lat * xy[i][1];
            bc_values[i][0] = ulx * e1x + uly * e2x;
            bc_values[i][1] = ulx * e1y + uly * e2y;
            bc_values[i][2] = 0.0;
        }
        for (i = 0; i < 4; ++i) {
            struct_append(bc, sizeof(bc), &used,
                          "%d,1,1,%.17g\n%d,2,2,%.17g\n%d,3,3,0\n",
                          i + 1, bc_values[i][0], i + 1, bc_values[i][1],
                          i + 1);
        }
        snprintf(text, sizeof(text),
                 "*NODE,NSET=NALL\n"
                 "1,0,0,0\n2,%.17g,%.17g,0\n3,%.17g,%.17g,0\n"
                 "4,%.17g,%.17g,0\n"
                 "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                 "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
                 "*BOUNDARY\n%s*STEP\n*STATIC\n*END STEP\n",
                 e1x, e1y, xy[2][0] * e1x + xy[2][1] * e2x,
                 xy[2][0] * e1y + xy[2][1] * e2y,
                 xy[3][0] * e1x + xy[3][1] * e2x,
                 xy[3][0] * e1y + xy[3][1] * e2y, bc);
        status = run_structure_case("membrane_inclined.inp", text, &model,
                                    &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < model.node_count; ++i) {
            STRUCT_CHECK(fabs(result.nodal_stress[i * 6] - 1.0) < 1.0e-5 &&
                             fabs(result.nodal_stress[i * 6 + 1] - 1.0) <
                                 1.0e-5 &&
                             fabs(result.nodal_stress[i * 6 + 3] - 1.0) <
                                 1.0e-5,
                         "倾斜 45° 薄膜整体应力应旋转为 σxx=σyy=σxy=1");
            STRUCT_CHECK(fabs(result.nodal_strain[i * 6] - 0.0007) < 1.0e-8 &&
                             fabs(result.nodal_strain[i * 6 + 1] - 0.0007) <
                                 1.0e-8 &&
                             fabs(result.nodal_strain[i * 6 + 3] - 0.0026) <
                                 1.0e-8,
                         "倾斜 45° 薄膜整体应变旋转应与解析一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 自由热膨胀：无应力、位移等于 αΔT*x/y。 */
    snprintf(text, sizeof(text),
             "%s%s*NSET,NSET=LEFT\n1,4\n"
             "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\nNALL,3,3\nLEFT,1,1\n1,2,2\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             base_nodes, quad_mesh);
    status = run_structure_case("membrane_thermal_free.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 1.0e-3) < 1.0e-9 &&
                     fabs(result.displacements[7] - 1.0e-3) < 1.0e-9 &&
                     fabs(result.displacements[10] - 1.0e-3) < 1.0e-9,
                 "自由热膨胀位移应等于 αΔT 乘坐标");
    {
        double max_free_stress = 0.0;
        for (i = 0; i < 24; ++i) {
            max_free_stress = fmax(max_free_stress,
                                   fabs(result.nodal_stress[i]));
        }
        STRUCT_CHECK(max_free_stress < 1.0e-9,
                     "自由热膨胀薄膜应力应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 约束热膨胀：双轴压应力 -E/(1-ν)*αΔT。 */
    snprintf(text, sizeof(text),
             "%s%s*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\nNALL,1,3\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             base_nodes, quad_mesh);
    status = run_structure_case("membrane_thermal_fixed.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        double expected = -1000.0 / 0.7 * 1.0e-3;
        STRUCT_CHECK(fabs(result.nodal_stress[0] - expected) < 1.0e-5 &&
                         fabs(result.nodal_stress[1] - expected) < 1.0e-5 &&
                         fabs(result.nodal_stress[3]) < 1.0e-9,
                     "全约束热膨胀应力应为双轴 -E/(1-ν)αΔT");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 重力与离心体力反力（全部节点固定使反力等于 -外力）。 */
    snprintf(text, sizeof(text),
             "%s%s*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\nNALL,1,3\n*STEP\n*STATIC\n"
             "*DLOAD\nEALL,GRAV,10.,0.,0.,-1.\n*END STEP\n",
             base_nodes, quad_mesh);
    status = run_structure_case("membrane_gravity.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        double rz = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            rz += result.reactions[i * 3 + 2];
        }
        STRUCT_CHECK(fabs(rz - 2.0) < 1.0e-9,
                     "薄膜重力总反力应等于 ρ t A g=2");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s%s*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\nNALL,1,3\n*STEP\n*STATIC\n"
             "*DLOAD\nEALL,CENTRIF,100.,0.,0.,0.,0.,0.,1.\n*END STEP\n",
             base_nodes, quad_mesh);
    status = run_structure_case("membrane_centrifugal.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        double rx = 0.0;
        double ry = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            rx += result.reactions[i * 3];
            ry += result.reactions[i * 3 + 1];
        }
        STRUCT_CHECK(fabs(rx + 10.0) < 1.0e-8 &&
                         fabs(ry + 10.0) < 1.0e-8,
                     "薄膜离心总反力应平衡 ρ t ω² ∫x/y dA=10");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 一致质量矩阵：单轴分量总和与对称性。 */
    {
        double coordinates[4][3] = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
                                    {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0}};
        CcxMembraneGeometry geometry;
        CcxMaterial material;
        double mass[12 * 12];
        double sum = 0.0;
        double symmetry_error = 0.0;
        int a;
        int b;

        init_test_material(&material, 1000.0, 0.3);
        material.density = 2.0;
        material.density_defined = 1;
        status = ccx_membrane_geometry_init(CCX_ELEMENT_M3D4,
                                            (const double (*)[3])coordinates,
                                            4, 0.1, &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_membrane_mass(&geometry, &material, mass, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (a = 0; a < 12; ++a) {
            for (b = 0; b < 12; ++b) {
                symmetry_error = fmax(symmetry_error,
                                      fabs(mass[a * 12 + b] -
                                           mass[b * 12 + a]));
            }
            if (a % 3 == 0) {
                for (b = 0; b < 12; b += 3) {
                    sum += mass[a * 12 + b];
                }
            }
        }
        STRUCT_CHECK(fabs(sum - 0.2) < 1.0e-12,
                     "薄膜一致质量单轴分量总和应等于 ρtA=0.2");
        STRUCT_CHECK(symmetry_error < 1.0e-12, "薄膜质量矩阵应反对称误差为零");
    }
}
