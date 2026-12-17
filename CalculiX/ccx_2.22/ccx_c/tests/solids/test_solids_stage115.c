#include "test_solids_common.h"
#include "output.h"
#include "../../src/elements/solid_internal.h"

/* 构造 11 节点 C3D8I 单位立方体几何（3 个内部节点位于中心）。 */
static int stage115_geometry(CcxSolidGeometry *geometry, CcxError *error)
{
    double coords[11][3];
    int i;

    for (i = 0; i < 8; ++i) {
        coords[i][0] = hex_unit_coords[i][0];
        coords[i][1] = hex_unit_coords[i][1];
        coords[i][2] = hex_unit_coords[i][2];
    }
    for (i = 8; i < 11; ++i) {
        coords[i][0] = coords[i][1] = coords[i][2] = 0.5;
    }
    return ccx_solid_geometry_init(CCX_ELEMENT_C3D8I,
                                   (const double (*)[3])coords, 11, 1.0,
                                   geometry, error);
}

/* 检查 C3D8I 形函数/质量形函数/8 点积分/常应变/外推/质量/各类载荷。 */
void test_stage115_c3d8i_module(void)
{
    CcxSolidGeometry geometry;
    CcxSolidShape shape;
    CcxMaterial material;
    CcxError error;
    const CcxQuadratureRule *rule;
    CcxSolidPointResult points[27];
    double u[33], k[33 * 33], m[33 * 33], load[33];
    double temp[11], point_stress[27 * 6], nodal[11 * 6];
    double sum;
    int point_count = 0, status, i, j;

    ccx_error_init(&error);
    SOLID_REQUIRE(ccx_solid_geometry_init(CCX_ELEMENT_C3D8I,
                      (const double (*)[3])hex_unit_coords, 8, 1.0,
                      &geometry, &error) != CCX_OK,
                  "C3D8I 应拒绝仅 8 节点几何");
    SOLID_REQUIRE(stage115_geometry(&geometry, &error) == CCX_OK, error.message);
    rule = ccx_solid_quadrature(CCX_ELEMENT_C3D8I);
    SOLID_REQUIRE(rule != NULL && rule->point_count == 8,
                  "C3D8I 应使用 8 点 2x2x2 高斯积分");
    status = ccx_solid_shape_evaluate(&geometry, &rule->points[0], &shape,
                                      &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum = 0.0;
    for (i = 0; i < 11; ++i) {
        sum += shape.shape[i];
    }
    {
        double r = rule->points[0].natural[0];
        double s = rule->points[0].natural[1];
        double t = rule->points[0].natural[2];
        SOLID_CHECK(fabs(sum - 1.0) < 1.0e-12 &&
                        fabs(shape.shape[8]) + fabs(shape.shape[9]) +
                                fabs(shape.shape[10]) < 1.0e-15,
                    "C3D8I 刚度形函数应为角节点单位分解且内部值为零");
        SOLID_CHECK(fabs(shape.derivative_global[8][0] + 4.0 * r) < 1.0e-12 &&
                        fabs(shape.derivative_global[9][1] + 4.0 * s) < 1.0e-12 &&
                        fabs(shape.derivative_global[10][2] + 4.0 * t) < 1.0e-12 &&
                        fabs(shape.derivative_global[8][1]) < 1.0e-12,
                    "C3D8I 内部不协调模式导数与 shape8hu 不一致");
        status = ccx_solid_mass_shape_evaluate(&geometry, &rule->points[0],
                                               &shape, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(fabs(shape.shape[8] - (1.0 - r * r)) < 1.0e-12 &&
                        fabs(shape.shape[9] - (1.0 - s * s)) < 1.0e-12 &&
                        fabs(shape.shape[10] - (1.0 - t * t)) < 1.0e-12,
                    "C3D8I 质量形函数内部节点气泡值错误");
    }
    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "M");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    material.density = 2.0;
    material.density_defined = 1;
    material.expansion = 1.0e-3;
    material.expansion_defined = 1;
    status = ccx_solid_stiffness(&geometry, &material, k, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 33 * 33; ++i) {
        if (fabs(k[i] - k[(i % 33) * 33 + i / 33]) > 1.0e-8) {
            SOLID_CHECK(0, "C3D8I 刚度矩阵应对称");
            break;
        }
    }
    memset(u, 0, sizeof(u));
    for (i = 0; i < 8; ++i) {
        u[i * 3] = 0.3;
        u[i * 3 + 1] = -0.2;
        u[i * 3 + 2] = 0.1;
    }
    SOLID_CHECK(max_matrix_vector_product(k, u, 33) < 1.0e-8,
                "C3D8I 角节点刚体平移不应产生单元力");
    memset(u, 0, sizeof(u));
    for (i = 0; i < 8; ++i) {
        u[i * 3] = 0.001 * geometry.node_coordinates[i][0] +
                   0.002 * geometry.node_coordinates[i][1];
    }
    memset(temp, 0, sizeof(temp));
    status = ccx_solid_integration_results(&geometry, &material, u, temp,
                                           points, 27, &point_count, &error);
    SOLID_REQUIRE(status == CCX_OK && point_count == 8, error.message);
    for (i = 0; i < point_count; ++i) {
        SOLID_CHECK(fabs(points[i].strain[0] - 0.001) < 1.0e-11 &&
                        fabs(points[i].strain[3] - 0.002) < 1.0e-11 &&
                        fabs(points[i].stress[3] -
                             (1000.0 / 2.6) * 0.002) < 1.0e-8,
                    "C3D8I 常应变/纯剪解析解不一致");
        for (j = 0; j < 6; ++j) {
            point_stress[i * 6 + j] = points[i].stress[j];
        }
    }
    status = ccx_solid_extrapolate_to_nodes(&geometry, point_stress,
                                            point_count, nodal, 6, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(nodal[0] - points[0].stress[0]) < 1.0e-8 &&
                    fabs(nodal[8 * 6]) + fabs(nodal[9 * 6]) +
                            fabs(nodal[10 * 6]) < 1.0e-15,
                "C3D8I 外推仅应输出角节点且内部节点保持零值");
    status = ccx_solid_mass(&geometry, &material, m, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum = 0.0;
    for (i = 0; i < 33 * 33; ++i) {
        sum += m[i];
    }
    SOLID_CHECK(fabs(sum - 27.0 * material.density) < 1.0e-8 &&
                    m[24 * 33 + 24] > 0.0 && fabs(m[24]) > 1.0e-12,
                "C3D8I 一致质量矩阵气泡质量或角-内部耦合错误");
    memset(load, 0, sizeof(load));
    status = ccx_solid_pressure_load(&geometry, 2, 3.0, load, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum = 0.0;
    for (i = 0; i < 8; ++i) {
        sum += load[i * 3 + 2];
    }
    SOLID_CHECK(fabs(sum + 3.0) < 1.0e-12 && fabs(load[24]) < 1.0e-15 &&
                    fabs(load[32]) < 1.0e-15,
                "C3D8I 面压力合力或内部节点零载荷错误");
    memset(load, 0, sizeof(load));
    {
        double accel[3] = {0.0, 0.0, -4.0};
        status = ccx_solid_body_load(&geometry, material.density, accel, load,
                                     &error);
    }
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum = 0.0;
    for (i = 0; i < 33; ++i) {
        sum += load[i];
    }
    SOLID_CHECK(fabs(sum + 8.0) < 1.0e-12 && fabs(load[30]) < 1.0e-15,
                "C3D8I 重力载荷合力或内部节点零载荷错误");
    memset(load, 0, sizeof(load));
    {
        double center[3] = {0.0, 0.0, 0.0}, axis[3] = {0.0, 0.0, 1.0};
        status = ccx_solid_centrifugal_load(&geometry, material.density, 4.0,
                                            center, axis, load, &error);
    }
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(isfinite(load[0]) && fabs(load[30]) + fabs(load[31]) +
                                            fabs(load[32]) < 1.0e-15,
                "C3D8I 离心载荷内部节点分量应为零");
    memset(load, 0, sizeof(load));
    for (i = 0; i < 11; ++i) {
        temp[i] = 20.0;
    }
    status = ccx_solid_thermal_load(&geometry, &material, temp, load, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum = 0.0;
    for (i = 0; i < 33; ++i) {
        sum += load[i];
    }
    SOLID_CHECK(fabs(sum) < 1.0e-9 && fabs(load[24]) < 1.0e-12 &&
                    fabs(load[30]) + fabs(load[32]) < 1.0e-12,
                "C3D8I 均匀热载荷合力及内部节点分量应为零");
}

/* 检查 C3D8I 悬臂弯曲相对 C3D8 改善及 DAT/FRD 内部节点排除。 */
void test_stage115_c3d8i_cantilever_and_output(void)
{
    static const char *const mesh =
        "*NODE,NSET=NALL\n"
        "1,0,4,0\n2,0,0,0\n3,5,0,0\n4,5,4,0\n"
        "5,0,4,1\n6,0,0,1\n7,5,0,1\n8,5,4,1\n"
        "9,10,0,0\n10,10,4,0\n11,10,0,1\n12,10,4,1\n"
        "13,15,0,0\n14,15,4,0\n15,15,0,1\n16,15,4,1\n"
        "17,20,0,0\n18,20,4,0\n19,20,0,1\n20,20,4,1\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,4,3,9,10,8,7,11,12\n"
        "3,10,9,13,14,12,11,15,16\n4,14,13,17,18,16,15,19,20\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,3\n6,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "17,3,-0.25\n18,3,-0.25\n19,3,-0.25\n20,3,-0.25\n"
        "*NODE PRINT\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n";
    static const char *const types[2] = {"C3D8", "C3D8I"};
    double tip[2] = {0.0, 0.0};
    int i;

    for (i = 0; i < 2; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        char text[4096], base[512], dat_path[544], frd_path[544], line[512];
        int status, rows = 0, in_disp = 0, mesh_nodes = 0, conn = 0, mode = 0;
        FILE *file;

        snprintf(text, sizeof(text), mesh, types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case(i == 0 ? "stage115_c3d8.inp"
                                         : "stage115_c3d8i.inp",
                                  text, &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        tip[i] = fabs(result.displacements[19 * 3 + 2]);
        if (i == 1) {
            SOLID_CHECK(model.node_count == 32 &&
                            ccx_model_output_node_count(&model) == 20 &&
                            fabs(tip[1] - 8.0) < 0.8 && tip[1] > 4.0 * tip[0],
                        "C3D8I 悬臂挠度/内部节点/输出计数错误");
            snprintf(base, sizeof(base), "%s/stage115_cant", g_solid_workdir);
            snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
            snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
            status = ccx_output_write_results(&model, &spec, &result, base,
                                              &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            file = fopen(dat_path, "r");
            SOLID_REQUIRE(file != NULL, "打开 C3D8I DAT 输出失败");
            while (fgets(line, sizeof(line), file) != NULL) {
                if (strstr(line, "displacements (vx,vy,vz)") != NULL) {
                    in_disp = 1;
                } else if (in_disp && line[0] == '\n' && rows > 0) {
                    break;
                } else if (in_disp && line[0] == ' ') {
                    long id = strtol(line, NULL, 10);
                    if (id >= 1 && id <= 20) {
                        ++rows;
                    }
                }
            }
            fclose(file);
            SOLID_CHECK(rows == 20, "C3D8I 默认节点打印应排除内部节点");
            file = fopen(frd_path, "r");
            SOLID_REQUIRE(file != NULL, "打开 C3D8I FRD 输出失败");
            while (fgets(line, sizeof(line), file) != NULL) {
                if (strncmp(line, "    2C", 6) == 0) {
                    mesh_nodes = atoi(line + 6);
                    mode = 1;
                } else if (strncmp(line, "    3C", 6) == 0) {
                    mode = 2;
                } else if (line[0] == ' ' && line[1] == '-' &&
                           line[2] == '3') {
                    mode = 0;
                } else if (mode == 2 && line[0] == ' ' && line[1] == '-' &&
                           line[2] == '2') {
                    const char *p = line + 3;
                    while (*p != '\0') {
                        while (*p == ' ') {
                            ++p;
                        }
                        if (*p != '\0') {
                            ++conn;
                        }
                        while (*p != '\0' && *p != ' ') {
                            ++p;
                        }
                    }
                }
            }
            fclose(file);
            SOLID_CHECK(mesh_nodes == 20 && conn == 32,
                        "C3D8I FRD 应排除内部节点且单元仅含 8 角节点");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
