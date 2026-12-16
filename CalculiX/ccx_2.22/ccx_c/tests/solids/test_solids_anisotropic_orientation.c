#include "test_solids_common.h"

/*
 * 检查所有三维实体单元的各向异性/正交各向异性刚度与各向同性退化一致性，
 * 以及 C3D8R 各向异性等效剪切模量沙漏刚度。
 */
void test_anisotropic_elastic_elements(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    CcxMaterial iso;
    CcxMaterial aniso;
    CcxMaterial aniso_shear;
    CcxError error;
    double dmat[36];
    int t;
    int i;
    int j;
    int status;

    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO");
    iso.young = 1000.0;
    iso.poisson = 0.25;
    iso.elastic_defined = 1;
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&iso, 3, 0, dmat, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    aniso = iso;
    aniso.elastic_type = CCX_ELASTIC_ANISOTROPIC;
    memcpy(aniso.elastic_matrix, dmat, sizeof(aniso.elastic_matrix));
    aniso.young = 0.0;
    aniso.poisson = 0.0;
    aniso_shear = aniso;
    aniso_shear.elastic_matrix[21] = 800.0;
    aniso_shear.elastic_matrix[28] = 800.0;
    aniso_shear.elastic_matrix[35] = 800.0;

    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        int dof_count;
        double *k_iso;
        double *k_aniso;
        double max_entry = 0.0;
        double max_diff = 0.0;
        double translation_max = 0.0;
        double *translation;

        status = create_anisotropic_test_geometry(types[t], &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_iso = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_iso));
        k_aniso = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                   sizeof(*k_aniso));
        translation = (double *)calloc((size_t)dof_count, sizeof(*translation));
        SOLID_REQUIRE(k_iso != NULL && k_aniso != NULL &&
                          translation != NULL,
                      "分配各向异性单元刚度数组失败");
        status = ccx_solid_stiffness(&geometry, &iso, k_iso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &aniso, k_aniso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = k_aniso[i * dof_count + j];
                if (fabs(k_iso[i * dof_count + j]) > max_entry) {
                    max_entry = fabs(k_iso[i * dof_count + j]);
                }
                if (fabs(value - k_iso[i * dof_count + j]) > max_diff) {
                    max_diff = fabs(value - k_iso[i * dof_count + j]);
                }
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-10 * max_entry + 1.0e-14,
                    "各向异性各向同性退化单元刚度应与各向同性一致");
        for (i = 0; i < geometry.node_count; ++i) {
            translation[i * 3] = 1.0;
        }
        for (i = 0; i < dof_count; ++i) {
            double residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += k_aniso[i * dof_count + j] * translation[j];
            }
            if (fabs(residual) > translation_max) {
                translation_max = fabs(residual);
            }
        }
        SOLID_CHECK(translation_max <= 1.0e-9 * max_entry + 1.0e-12,
                    "各向异性单元刚度对刚体平移应无节点力");
        if (types[t] == CCX_ELEMENT_C3D8R) {
            double *h_iso = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*h_iso));
            double *h_aniso = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*h_aniso));
            double *h_shear = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*h_shear));
            double hourglass_diff = 0.0;
            double hourglass_scale_diff = 0.0;
            SOLID_REQUIRE(h_iso != NULL && h_aniso != NULL && h_shear != NULL,
                          "分配各向异性沙漏刚度数组失败");
            status = ccx_solid_hourglass_stiffness(&geometry, &iso, h_iso,
                                                   &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_hourglass_stiffness(&geometry, &aniso,
                                                   h_aniso, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_hourglass_stiffness(&geometry, &aniso_shear,
                                                   h_shear, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < dof_count * dof_count; ++i) {
                if (fabs(h_aniso[i] - h_iso[i]) > hourglass_diff) {
                    hourglass_diff = fabs(h_aniso[i] - h_iso[i]);
                }
                if (fabs(h_shear[i] - 2.0 * h_iso[i]) >
                    hourglass_scale_diff) {
                    hourglass_scale_diff =
                        fabs(h_shear[i] - 2.0 * h_iso[i]);
                }
            }
            SOLID_CHECK(hourglass_diff <= 1.0e-10 * max_entry + 1.0e-14,
                        "各向同性退化各向异性 C3D8R 沙漏刚度应一致");
            SOLID_CHECK(hourglass_scale_diff <=
                            1.0e-10 * max_entry + 1.0e-14,
                        "C3D8R 沙漏刚度应随等效剪切对角均值缩放");
            free(h_iso);
            free(h_aniso);
            free(h_shear);
        }
        free(k_iso);
        free(k_aniso);
        free(translation);
    }
}

/*
 * 检查各向异性耦合矩阵下全部三维实体类型的常应变积分点结果与直接矩阵乘积一致。
 */
void test_anisotropic_element_results(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double strain[6] = {
        0.001, -0.0004, 0.0002, 0.002, -0.0006, 0.001
    };
    CcxMaterial iso;
    CcxMaterial aniso;
    CcxError error;
    double dmat[36];
    double expected_stress[6];
    double max_stress = 0.0;
    int t;
    int i;
    int j;
    int status;

    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO");
    iso.young = 1000.0;
    iso.poisson = 0.25;
    iso.elastic_defined = 1;
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&iso, 3, 0, dmat, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    dmat[0 * 6 + 3] = 100.0;
    dmat[3 * 6 + 0] = 100.0;
    dmat[1 * 6 + 4] = -50.0;
    dmat[4 * 6 + 1] = -50.0;
    dmat[2 * 6 + 5] = 70.0;
    dmat[5 * 6 + 2] = 70.0;
    status = ccx_elastic_matrix_validate(dmat, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    aniso = iso;
    aniso.elastic_type = CCX_ELASTIC_ANISOTROPIC;
    memcpy(aniso.elastic_matrix, dmat, sizeof(aniso.elastic_matrix));
    aniso.young = 0.0;
    aniso.poisson = 0.0;
    memset(expected_stress, 0, sizeof(expected_stress));
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            expected_stress[i] += dmat[i * 6 + j] * strain[j];
        }
        if (fabs(expected_stress[i]) > max_stress) {
            max_stress = fabs(expected_stress[i]);
        }
    }

    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidPointResult points[64];
        double *displacement;
        int dof_count;
        int point_count = 0;
        double strain_error = 0.0;
        double stress_error = 0.0;

        status = create_anisotropic_test_geometry(types[t], &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        displacement = (double *)calloc((size_t)dof_count,
                                        sizeof(*displacement));
        SOLID_REQUIRE(displacement != NULL, "分配各向异性结果测试位移失败");
        for (i = 0; i < geometry.node_count; ++i) {
            double x = geometry.node_coordinates[i][0];
            double y = geometry.node_coordinates[i][1];
            double z = geometry.node_coordinates[i][2];
            displacement[i * 3] =
                strain[0] * x + 0.5 * strain[3] * y + 0.5 * strain[4] * z;
            displacement[i * 3 + 1] =
                strain[1] * y + 0.5 * strain[3] * x + 0.5 * strain[5] * z;
            displacement[i * 3 + 2] =
                strain[2] * z + 0.5 * strain[4] * x + 0.5 * strain[5] * y;
        }
        status = ccx_solid_integration_results(
            &geometry, &aniso, displacement, NULL, points, 64, &point_count,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(point_count == geometry.info->integration_point_count,
                    "各向异性积分点结果数量应与单元类型一致");
        for (i = 0; i < point_count; ++i) {
            for (j = 0; j < 6; ++j) {
                double sd = fabs(points[i].strain[j] - strain[j]);
                double td = fabs(points[i].stress[j] - expected_stress[j]);
                if (sd > strain_error) {
                    strain_error = sd;
                }
                if (td > stress_error) {
                    stress_error = td;
                }
            }
        }
        SOLID_CHECK(strain_error <= 1.0e-10,
                    "各向异性单元线性应变场应精确重现");
        SOLID_CHECK(stress_error <= 1.0e-8 * (max_stress + 1.0),
                    "各向异性单元常应变应力应与直接矩阵乘积一致");
        free(displacement);
    }
}

/*
 * 检查各向异性实体的质量、重力、离心载荷路径和温度/二维/轴对称明确拒绝。
 */
void test_anisotropic_solid_loads_and_rejections(void)
{
    CcxMaterial iso;
    CcxMaterial aniso;
    CcxSolidGeometry geometry;
    CcxSolidGeometry plane_geometry;
    CcxSolidGeometry axisym_geometry;
    CcxError error;
    double dmat[36];
    double mass[24 * 24];
    double load[24];
    double acceleration[3] = {0.0, 0.0, -10.0};
    double center[3] = {0.0, 0.0, 0.0};
    double axis[3] = {0.0, 0.0, 1.0};
    double temperature_change[8];
    double sum_mass = 0.0;
    double sum[3] = {0.0, 0.0, 0.0};
    int i;
    int status;

    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO");
    iso.young = 1000.0;
    iso.poisson = 0.25;
    iso.elastic_defined = 1;
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&iso, 3, 0, dmat, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    aniso = iso;
    aniso.elastic_type = CCX_ELASTIC_ANISOTROPIC;
    memcpy(aniso.elastic_matrix, dmat, sizeof(aniso.elastic_matrix));
    aniso.young = 0.0;
    aniso.poisson = 0.0;
    aniso.density = 2.0;
    aniso.density_defined = 1;
    status = ccx_solid_geometry_init(
        CCX_ELEMENT_C3D8, (const double (*)[3])hex_unit_coords, 8, 1.0,
        &geometry, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(mass, 0, sizeof(mass));
    status = ccx_solid_mass(&geometry, &aniso, mass, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        int j;
        for (j = 0; j < 8; ++j) {
            sum_mass += mass[(i * 3) * 24 + (j * 3)];
        }
    }
    SOLID_CHECK(fabs(sum_mass - 2.0) < 1.0e-10,
                "各向异性材料一致质量总质量应为密度乘体积");
    memset(load, 0, sizeof(load));
    status = ccx_solid_body_load(&geometry, aniso.density, acceleration,
                                 load, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum[0] = sum[1] = sum[2] = 0.0;
    for (i = 0; i < 8; ++i) {
        sum[0] += load[i * 3];
        sum[1] += load[i * 3 + 1];
        sum[2] += load[i * 3 + 2];
    }
    SOLID_CHECK(fabs(sum[0]) < 1.0e-10 && fabs(sum[1]) < 1.0e-10 &&
                    fabs(sum[2] + 20.0) < 1.0e-10,
                "各向异性材料重力载荷合力应为密度乘体积乘重力");
    memset(load, 0, sizeof(load));
    status = ccx_solid_centrifugal_load(&geometry, aniso.density, 1.0,
                                        center, axis, load, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum[0] = sum[1] = sum[2] = 0.0;
    for (i = 0; i < 8; ++i) {
        sum[0] += load[i * 3];
        sum[1] += load[i * 3 + 1];
        sum[2] += load[i * 3 + 2];
    }
    SOLID_CHECK(fabs(sum[0] - 1.0) < 1.0e-10 &&
                    fabs(sum[1] - 1.0) < 1.0e-10 &&
                    fabs(sum[2]) < 1.0e-10,
                "各向异性材料离心载荷合力应与密度、ω² 和体积一致");
    for (i = 0; i < 8; ++i) {
        temperature_change[i] = 1.0;
    }
    memset(load, 0, sizeof(load));
    status = ccx_solid_thermal_load(&geometry, &aniso, temperature_change,
                                    load, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "EXPANSION") != NULL,
                "各向异性实体缺少 *EXPANSION 时热载荷应明确报错");
    ccx_error_init(&error);
    for (i = 0; i < 8; ++i) {
        temperature_change[i] = 0.0;
    }
    status = ccx_solid_thermal_load(&geometry, &aniso, temperature_change,
                                    load, &error);
    SOLID_CHECK(status == CCX_OK, "各向异性实体零温差热载荷应返回零");

    status = create_unit_geometry(CCX_ELEMENT_CPE4, 1.0, &plane_geometry);
    SOLID_REQUIRE(status == CCX_OK, "构造平面应变几何失败");
    memset(load, 0, sizeof(load));
    {
        double k_iso[64];
        double k_aniso[64];
        double max_diff = 0.0;
        double max_value = 0.0;

        memset(k_iso, 0, sizeof(k_iso));
        memset(k_aniso, 0, sizeof(k_aniso));
        status = ccx_solid_stiffness(&plane_geometry, &iso, k_iso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&plane_geometry, &aniso, k_aniso,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 64; ++i) {
            if (fabs(k_iso[i] - k_aniso[i]) > max_diff) {
                max_diff = fabs(k_iso[i] - k_aniso[i]);
            }
            if (fabs(k_iso[i]) > max_value) {
                max_value = fabs(k_iso[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "各向异性平面应变各向同性退化刚度应与各向同性一致");
    }
    ccx_error_init(&error);
    status = create_axisym_geometry(CCX_ELEMENT_CAX4, 1.0, 1.0,
                                    &axisym_geometry);
    SOLID_REQUIRE(status == CCX_OK, "构造轴对称几何失败");
    {
        double k_iso[64];
        double k_aniso[64];
        double max_diff = 0.0;
        double max_value = 0.0;

        memset(k_iso, 0, sizeof(k_iso));
        memset(k_aniso, 0, sizeof(k_aniso));
        status = ccx_solid_stiffness(&axisym_geometry, &iso, k_iso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&axisym_geometry, &aniso, k_aniso,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 64; ++i) {
            if (fabs(k_iso[i] - k_aniso[i]) > max_diff) {
                max_diff = fabs(k_iso[i] - k_aniso[i]);
            }
            if (fabs(k_iso[i]) > max_value) {
                max_value = fabs(k_iso[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "各向异性轴对称各向同性退化刚度应与各向同性一致");
    }
}

/*
 * 检查各向异性/正交各向异性三维实体线性静力输入的单轴、剪切结果和 NLGEOM 拒绝。
 */
void test_anisotropic_static_inputs(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const aniso_uniaxial =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,2000,0,0,3000,0,0,0,400,0,0,0,0,500,0,0,0,0,0,600\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const ortho_uniaxial =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500\n600\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const aniso_shear =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,2000,0,0,3000,0,0,0,400,0,0,0,0,500,0,0,0,0,0,600\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,3\n5,2,3\n6,2,3\n7,2,3\n8,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,1,0.75\n6,1,0.75\n7,1,0.75\n8,1,0.75\n*END STEP\n";
    static const char *const aniso_nlgeom =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,2000,0,0,3000,0,0,0,400,0,0,0,0,500,0,0,0,0,0,600\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    /* 各向异性对角刚度单轴拉伸：εzz = σzz / D3333。 */
    snprintf(text, sizeof(text), "%s%s", prefix, aniso_uniaxial);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso_uniaxial.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3]) < 1.0e-12 &&
                        fabs(result.displacements[i * 3 + 1]) < 1.0e-12,
                    "各向异性对角刚度单轴拉伸不应产生横向位移");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] -
                         (i >= 4 ? 0.001 : 0.0)) < 1.0e-10,
                    "各向异性单轴拉伸 z 位移应为 σzz/D3333");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6] ) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 1]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 3]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 4]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 5]) < 1.0e-8,
                    "各向异性单轴拉伸横向和剪应力应为零");
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] - 3.0) < 1.0e-7,
                    "各向异性单轴拉伸 σzz 应等于 3");
    }
    {
        double rx = 0.0;
        double ry = 0.0;
        double rz = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            rx += result.reactions[i * 3];
            ry += result.reactions[i * 3 + 1];
            rz += result.reactions[i * 3 + 2];
        }
        SOLID_CHECK(fabs(rx) < 1.0e-7 && fabs(ry) < 1.0e-7 &&
                        fabs(rz + 3.0) < 1.0e-7,
                    "各向异性单轴拉伸总反力应平衡外力");
    }
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "各向异性单轴拉伸自由残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 正交各向异性 9 常数同一单轴问题应与各向异性对角矩阵结果一致。 */
    snprintf(text, sizeof(text), "%s%s", prefix, ortho_uniaxial);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("ortho_uniaxial.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] - 0.001) <
                        1.0e-10,
                    "正交各向异性单轴拉伸 z 位移应为 σzz/D3333");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] - 3.0) < 1.0e-7,
                    "正交各向异性单轴拉伸 σzz 应等于 3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向异性简单剪切：顶面 x 载荷，σxz = D1313 * γxz。 */
    snprintf(text, sizeof(text), "%s%s", prefix, aniso_shear);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso_shear.inp", text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3] - 0.006) < 1.0e-9,
                    "各向异性简单剪切顶面 x 位移应为 τ/D1313");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2]) < 1.0e-12,
                    "各向异性简单剪切顶面 z 位移应为零");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 4] - 3.0) < 1.0e-7,
                    "各向异性简单剪切 σxz 应等于 3");
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 1]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 2]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 3]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 5]) < 1.0e-8,
                    "各向异性简单剪切其他应力分量应为零");
    }
    {
        double rx = 0.0;
        double ry = 0.0;
        double rz = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            rx += result.reactions[i * 3];
            ry += result.reactions[i * 3 + 1];
            rz += result.reactions[i * 3 + 2];
        }
        SOLID_CHECK(fabs(rx + 3.0) < 1.0e-7 && fabs(ry) < 1.0e-7 &&
                        fabs(rz) < 1.0e-7,
                    "各向异性简单剪切总反力应平衡外力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向异性与 NLGEOM 组合在分析入口明确拒绝。 */
    snprintf(text, sizeof(text), "%s%s", prefix, aniso_nlgeom);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso_nlgeom.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "非线性") != NULL,
                "各向异性线弹性与 NLGEOM 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查实体单元材料方向变换：正交各向异性 90 度旋转与性质交换材料一致、
 * 任意方向与直接旋转材料矩阵一致、各向同性旋转不变、温度相关矩阵与
 * 方向组合一致（含 C3D8R 沙漏剪切模量）。
 */
void test_orientation_solid_elements(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D8, CCX_ELEMENT_C3D8R,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double ortho_constants[9] = {
        1000.0, 300.0, 2000.0, 200.0, 250.0, 3000.0,
        400.0, 500.0, 600.0
    };
    static const double swapped_constants[9] = {
        2000.0, 300.0, 1000.0, 250.0, 200.0, 3000.0,
        400.0, 600.0, 500.0
    };
    static const double ortho_constants2[9] = {
        2000.0, 600.0, 4000.0, 400.0, 500.0, 6000.0,
        800.0, 1000.0, 1200.0
    };
    static const double swap_xy_axes[9] = {
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    };
    static const double arbitrary_axes[9] = {
        1.0 / 3.0, 2.0 / 3.0, -2.0 / 3.0,
        2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0,
        2.0 / 3.0, -2.0 / 3.0, -1.0 / 3.0
    };
    CcxMaterial ortho_material;
    CcxMaterial swapped_material;
    CcxMaterial rotated_material;
    CcxMaterial iso_material;
    CcxError error;
    int t;
    int status;

    ccx_error_init(&error);
    status = build_orientation_probe_material(&ortho_material,
                                              ortho_constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = build_orientation_probe_material(&swapped_material,
                                              swapped_constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(&iso_material, 0, sizeof(iso_material));
    snprintf(iso_material.name, sizeof(iso_material.name), "ISO");
    iso_material.young = 1000.0;
    iso_material.poisson = 0.25;
    iso_material.elastic_defined = 1;
    iso_material.elastic_type = CCX_ELASTIC_ISOTROPIC;

    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidGeometry rotated_geometry;
        double *k_ref;
        double *k_rotated;
        double *k_swapped;
        double *k_global;
        int dof_count;
        double max_value = 0.0;
        double max_diff = 0.0;
        int i;
        int j;

        status = create_anisotropic_test_geometry(types[t], &geometry,
                                                  &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_ref = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_ref));
        k_rotated = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*k_rotated));
        k_swapped = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*k_swapped));
        k_global = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                    sizeof(*k_global));
        SOLID_REQUIRE(k_ref != NULL && k_rotated != NULL &&
                          k_swapped != NULL && k_global != NULL,
                      "分配材料方向实体刚度数组失败");

        status = ccx_solid_stiffness(&geometry, &ortho_material, k_ref,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, swap_xy_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry, &ortho_material,
                                     k_rotated, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &swapped_material, k_swapped,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_swapped[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ref[i]) > max_value) {
                max_value = fabs(k_ref[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "90 度方向旋转单元刚度应与交换 x/y 性质的材料一致");

        /* 任意方向变换应与把旋转后矩阵直接作为材料矩阵的刚度一致。 */
        rotated_material = ortho_material;
        rotated_material.elastic_type = CCX_ELASTIC_ANISOTROPIC;
        status = ccx_elastic_matrix_rotate(
            ortho_material.elastic_matrix, arbitrary_axes,
            rotated_material.elastic_matrix, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, arbitrary_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry, &ortho_material,
                                     k_rotated, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &rotated_material, k_global,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_global[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_global[i]) > max_value) {
                max_value = fabs(k_global[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "任意方向材料方向变换应与直接旋转刚度矩阵一致");

        /* 各向同性材料施加方向不应改变单元刚度。 */
        status = ccx_solid_stiffness(&geometry, &iso_material, k_ref, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, arbitrary_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry, &iso_material,
                                     k_rotated, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_ref[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ref[i]) > max_value) {
                max_value = fabs(k_ref[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "各向同性材料方向变换不应改变单元刚度");
        (void)j;
        free(k_ref);
        free(k_rotated);
        free(k_swapped);
        free(k_global);
    }

    /* 温度相关正交各向异性与方向组合：200 度中点矩阵再旋转。 */
    {
        CcxModel temperature_model;
        CcxSolidGeometry geometry;
        CcxSolidGeometry rotated_geometry;
        CcxSolidGeometry constant_geometry;
        CcxMaterial constant_material;
        double temperatures[CCX_MAX_ELEMENT_NODES];
        double midpoint[36];
        double rotated_midpoint[36];
        double *k_temperature;
        double *k_constant;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        ccx_error_init(&error);
        ccx_model_init(&temperature_model);
        SOLID_REQUIRE(ccx_model_add_material(&temperature_model, "TEMP",
                                             &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                          &temperature_model, 0, ortho_constants, 100.0,
                          &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                          &temperature_model, 0, ortho_constants2, 300.0,
                          &error) == CCX_OK,
                      error.message);
        status = create_anisotropic_test_geometry(CCX_ELEMENT_C3D8R,
                                                  &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        for (i = 0; i < geometry.node_count; ++i) {
            temperatures[i] = 200.0;
        }
        status = ccx_solid_geometry_set_temperature(
            &geometry, temperatures, geometry.node_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, swap_xy_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        k_temperature = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_temperature));
        k_constant = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_constant));
        SOLID_REQUIRE(k_temperature != NULL && k_constant != NULL,
                      "分配温度方向实体刚度数组失败");
        status = ccx_solid_stiffness(
            &rotated_geometry, &temperature_model.materials[0],
            k_temperature, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(&constant_material, 0, sizeof(constant_material));
        snprintf(constant_material.name, sizeof(constant_material.name),
                 "MID");
        constant_material.elastic_type = CCX_ELASTIC_ANISOTROPIC;
        constant_material.elastic_defined = 1;
        for (i = 0; i < 36; ++i) {
            midpoint[i] = 0.5 *
                          (temperature_model.materials[0]
                               .elastic_matrix_points[0]
                               .matrix[i] +
                           temperature_model.materials[0]
                               .elastic_matrix_points[1]
                               .matrix[i]);
        }
        status = ccx_elastic_matrix_rotate(
            midpoint, swap_xy_axes, rotated_midpoint, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memcpy(constant_material.elastic_matrix, rotated_midpoint,
               sizeof(rotated_midpoint));
        constant_geometry = geometry;
        constant_geometry.material_rotation_defined = 0;
        status = ccx_solid_stiffness(&constant_geometry, &constant_material,
                                     k_constant, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_temperature[i] - k_constant[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_constant[i]) > max_value) {
                max_value = fabs(k_constant[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "温度相关各向异性方向变换应与中点旋转矩阵一致");
        free(k_temperature);
        free(k_constant);
        ccx_model_free(&temperature_model);
    }
}

/*
 * 检查线性静力输入路径中材料方向对正交各向异性单轴拉伸的影响、各向同性
 * 方向不变性以及温度相关各向异性初始温度矩阵求值。
 */
void test_orientation_static_inputs(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const oriented_uniaxial =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500,600\n"
        "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const temperature_uniaxial =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500,600,100.\n"
        "2000,0,4000,0,0,6000,800,1000,1200,300.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,200.\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const isotropic_reference =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const isotropic_oriented =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const temperature_field_rejected =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500,600,100.\n"
        "2000,0,4000,0,0,6000,800,1000,1200,300.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,250.\n"
        "*CLOAD\n5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    int i;
    int status;
    double max_diff;

    /* 方向使全局 z 对应局部 1 方向，单轴 z 位移应为 σzz/D1111。 */
    snprintf(text, sizeof(text), "%s%s", prefix, oriented_uniaxial);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("orientation_uniaxial.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(model.orientation_count == 1 &&
                    model.sections[0].orientation_index == 0,
                "静力输入应保存材料方向");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] - 0.003) <
                        1.0e-10,
                    "方向旋转后单轴 z 位移应为 σzz/D1111");
        SOLID_CHECK(fabs(result.displacements[i * 3]) < 1.0e-12 &&
                        fabs(result.displacements[i * 3 + 1]) < 1.0e-12,
                    "方向旋转单轴拉伸不应产生横向位移");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] - 3.0) <
                        1.0e-7,
                    "方向旋转单轴拉伸整体 σzz 应等于 3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度相关正交各向异性使用初始温度 200 度的中点矩阵。 */
    snprintf(text, sizeof(text), "%s%s", prefix, temperature_uniaxial);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("orientation_temperature_uniaxial.inp",
                              text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] -
                         3.0 / 4500.0) < 1.0e-11,
                    "初始温度处温度相关各向异性单轴位移应使用插值刚度");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] - 3.0) <
                        1.0e-7,
                    "温度相关各向异性单轴拉伸 σzz 应等于 3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向同性材料带方向与不带方向结果一致。 */
    snprintf(text, sizeof(text), "%s%s", prefix, isotropic_reference);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("orientation_iso_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", prefix, isotropic_oriented);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("orientation_iso_or.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.displacements[i] -
                           reference.displacements[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    SOLID_CHECK(max_diff < 1.0e-14,
                "各向同性材料施加方向不应改变静力位移");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度相关各向异性未定义 *EXPANSION 时热载荷在分析入口明确报错。 */
    snprintf(text, sizeof(text), "%s%s", prefix, temperature_field_rejected);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("orientation_temperature_missing_exp.inp",
                              text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "EXPANSION") != NULL,
                "温度相关各向异性缺少 *EXPANSION 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
