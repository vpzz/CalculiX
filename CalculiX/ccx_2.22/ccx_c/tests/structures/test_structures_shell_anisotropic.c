#include "test_structures_common.h"
#include "output.h"

/*
 * 检查壳单元各向异性/正交各向异性/工程常数线弹性的解析、解析解、温度相关
 * 弹性矩阵、各向同性热膨胀、整体坐标变换、S4/S8 单元和 DAT/FRD 输出。
 */

static const char *const shell_mesh =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n";

/* 21 分量 ANISOTROPIC 常数：各向同性基体加 xx-xy、zz-xy 耦合，
 * 横向剪切对角元取 D_xz,xz=500、D_yz,yz=300（等效剪切模量 400）。 */
static const char *const aniso_material =
    "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
    "1346.1538461538462,576.9230769230769,1346.1538461538462,"
    "576.9230769230769,576.9230769230769,1346.1538461538462\n"
    "100.,0.,40.,384.6153846153846,0.,0.,0.,0.,500.\n"
    "0.,0.,0.,0.,0.,300.\n";

/* 与各向同性 E=1000,nu=0.3 退化的 ORTHO 9 刚度常数。 */
static const char *const ortho_material =
    "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
    "1346.1538461538462,576.9230769230769,1346.1538461538462,"
    "576.9230769230769,576.9230769230769,1346.1538461538462,"
    "384.6153846153846,384.6153846153846,384.6153846153846\n";

/* 与各向同性 E=1000,nu=0.3 退化的 ENGINEERING CONSTANTS 9 常数。 */
static const char *const engineering_material =
    "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
    "1000.,1000.,1000.,0.3,0.3,0.3,"
    "384.6153846153846,384.6153846153846,384.6153846153846\n";

static const char *const isotropic_material =
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";

/* 膜拉伸边界与载荷：节点 1、4 全固定，节点 2、3 仅 x 自由并各受 5 载荷。 */
static const char *const membrane_step =
    "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
    "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
    "*EQUATION\n2\n2,1,1.,3,1,-1.\n"
    "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n3,1,5.\n*END STEP\n";

/*
 * 解析仅含给定材料块和 S4 壳的统一测试输入并返回材料副本。
 * material_text：材料关键字块；material：输出材料副本；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_shell_material(const char *material_text,
                                CcxMaterial *material, CcxError *error)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", shell_mesh, material_text,
             membrane_step);
    ccx_error_init(error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("shell_material_case.inp", text, &model,
                                  &spec, error);
    if (status == CCX_OK) {
        if (model.material_count > 0) {
            *material = model.materials[0];
        } else {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "材料解析结果为空");
            status = error->code;
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status;
}

/*
 * 检查输入解析失败且错误信息包含指定子串。
 * name：测试文件名；text：输入文本；needle：期望错误信息子串。
 * 返回值：符合预期返回 1，否则返回 0。
 */
static int expect_structure_parse_failure(const char *name, const char *text,
                                          const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case(name, text, &model, &spec, &error);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status != CCX_OK && strstr(error.message, needle) != NULL;
}

/*
 * 计算两个材料在同一壳几何下的整体刚度矩阵最大绝对差。
 * geometry：壳几何；first、second：材料；difference：输出最大绝对差；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int shell_stiffness_difference(const CcxShellGeometry *geometry,
                                      const CcxMaterial *first,
                                      const CcxMaterial *second,
                                      double *difference, CcxError *error)
{
    double k1[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double k2[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    int dof_count = geometry->node_count * 6;
    double maximum = 0.0;
    int i;
    int status;

    status = ccx_shell_stiffness(geometry, first, k1, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_shell_stiffness(geometry, second, k2, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < dof_count * dof_count; ++i) {
        double value = fabs(k1[i] - k2[i]);
        if (value > maximum) {
            maximum = value;
        }
    }
    *difference = maximum;
    return CCX_OK;
}

/*
 * 读取 .dat 位移块中指定节点的三分量位移。
 * path：DAT 路径；node_id：节点编号；values：输出三分量。返回值：找到返回 1。
 */
static int read_dat_displacement(const char *path, int node_id,
                                 double values[3])
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "displacements (vx,vy,vz)") != NULL) {
            in_block = 1;
            continue;
        }
        if (in_block) {
            long long id;
            double v[3];
            if (sscanf(line, "%lld %lf %lf %lf", &id, &v[0], &v[1],
                       &v[2]) == 4 && id == node_id) {
                values[0] = v[0];
                values[1] = v[1];
                values[2] = v[2];
                found = 1;
                break;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 读取 .dat 应力块中指定单元首个积分点的六分量应力。
 * path：DAT 路径；element_id：单元编号；values：输出六分量。
 * 返回值：找到返回 1。
 */
static int read_dat_stress(const char *path, int element_id,
                           double values[6])
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "stresses (elem") != NULL) {
            in_block = 1;
            continue;
        }
        if (in_block) {
            long long id;
            int ip;
            double v[6];
            if (sscanf(line, "%lld %d %lf %lf %lf %lf %lf %lf", &id, &ip,
                       &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 8 &&
                id == element_id) {
                memcpy(values, v, sizeof(v));
                found = 1;
                break;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 读取 FRD 文件指定结果块中某节点某分量的数值。
 * path：FRD 路径；block：块名；node_id：节点号；component：分量索引；
 * value：输出数值。返回值：找到返回 1。
 */
static int read_frd_value(const char *path, const char *block, int node_id,
                          int component, double *value)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];
            in_block = sscanf(line + 3, "%31s", name) == 1 &&
                       strcmp(name, block) == 0;
            continue;
        }
        if (in_block && strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            continue;
        }
        if (in_block && strncmp(line, " -1", 3) == 0) {
            long id = strtol(line + 3, NULL, 10);
            if (id == node_id) {
                char field[16];
                memcpy(field, line + 13 + 12 * component, 12);
                field[12] = '\0';
                *value = strtod(field, NULL);
                found = 1;
                break;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 测试壳各向异性解析、壳载荷路径与拒绝边界。
 */
void test_shell_anisotropic(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char text[8192];
    int status;

    /* ANISOTROPIC/ORTHO/ENGINEERING 壳均接受解析。 */
    {
        const char *blocks[3] = {aniso_material, ortho_material,
                                 engineering_material};
        CcxElasticType types[3] = {CCX_ELASTIC_ANISOTROPIC,
                                   CCX_ELASTIC_ORTHOTROPIC,
                                   CCX_ELASTIC_ENGINEERING};
        int i;

        for (i = 0; i < 3; ++i) {
            CcxMaterial material;

            status = parse_shell_material(blocks[i], &material, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(material.elastic_type == types[i],
                         "壳材料应保存正确的各向异性弹性类型");
        }
    }

    /* 温度相关 ORTHO 壳与壳各向异性膨胀接受；ORIENTATION 与复合材料拒绝。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1346.1538461538462,576.9230769230769,1346.1538461538462,"
             "576.9230769230769,576.9230769230769,1346.1538461538462,"
             "384.6153846153846,384.6153846153846,384.6153846153846,20.\n"
             "2692.3076923076924,1153.8461538461538,2692.3076923076924,"
             "1153.8461538461538,1153.8461538461538,2692.3076923076924,"
             "769.2307692307692,769.2307692307692,769.2307692307692,80.\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*STEP\n*STATIC\n*END STEP\n", shell_mesh);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("shell_ortho_temp.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.materials[0].elastic_temperature_dependent == 1,
                 "温度相关正交各向异性壳弹性应接受解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1346.1538461538462,576.9230769230769,1346.1538461538462,"
             "576.9230769230769,576.9230769230769,1346.1538461538462,"
             "384.6153846153846,384.6153846153846,384.6153846153846\n"
             "*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*STEP\n*STATIC\n*END STEP\n", shell_mesh);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("shell_ortho_exp.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.materials[0].expansion_type ==
                     CCX_EXPANSION_ORTHOTROPIC,
                 "壳单元应接受 ORTHO 热膨胀解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n0.1\n"
             "*STEP\n*STATIC\n*END STEP\n", shell_mesh);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("shell_orientation.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.section_count == 1 &&
                     model.sections[0].orientation_index == 0,
                 "壳 ORIENTATION 应保存材料方向索引");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,COMPOSITE\n"
             "0.1,EL,0.\n*STEP\n*STATIC\n*END STEP\n", shell_mesh);
    STRUCT_CHECK(expect_structure_parse_failure("shell_composite.inp", text,
                                                "互斥"),
                 "壳 COMPOSITE 与 MATERIAL 互斥应明确报错");

    /* 各向异性壳与 NLGEOM 组合保持拒绝。 */
    snprintf(text, sizeof(text), "%s%s%s",
             shell_mesh, aniso_material, membrane_step);
    {
        char *step = strstr(text, "*STEP\n*STATIC");

        if (step != NULL) {
            memmove(step + 12, step + 5, strlen(step + 5) + 1);
            memcpy(step + 5, ",NLGEOM", 7);
        }
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_structure_case("shell_aniso_nlgeom.inp", text, &model,
                                  &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(&model, &spec, &result, &error);
    }
    STRUCT_CHECK(status != CCX_OK &&
                     strstr(error.message, "几何非线性") != NULL,
                 "各向异性壳与 NLGEOM 组合应明确拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试各向异性壳解析解、正交/工程各向同性极限、剪切刚度、S8 弯曲、
 * 旋转整体变换、温度相关弹性与各向同性膨胀以及 DAT/FRD 输出。
 */
void test_shell_anisotropic_analytic(void)
{
    static const double d00 = 1098.901098901099;
    static const double d10 = 329.6703296703297;
    static const double d20 = 82.85714285714286;
    static const double d11 = 1098.901098901099;
    static const double d21 = -17.142857142857142;
    static const double d22 = 383.4268131868132;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial aniso;
    CcxMaterial ortho;
    CcxMaterial isotropic;
    CcxShellGeometry geometry;
    char text[8192];
    int status;
    int i;

    /* 各向异性 S4 膜拉伸解析：sigma=(100,30,0,7.54,0,0)，u=0.091。 */
    snprintf(text, sizeof(text), "%s%s%s", shell_mesh, aniso_material,
             membrane_step);
    status = run_structure_case("shell_aniso_membrane.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.091) < 1.0e-9 &&
                     fabs(result.displacements[6] - 0.091) < 1.0e-9,
                 "各向异性壳膜拉伸位移应等于 100/D00");
    STRUCT_CHECK(fabs(result.element_stress[0] - 100.0) < 1.0e-8 &&
                     fabs(result.element_stress[1] - 30.0) < 1.0e-8 &&
                     fabs(result.element_stress[2]) < 1.0e-9 &&
                     fabs(result.element_stress[3] - 7.54) < 1.0e-8 &&
                     fabs(result.element_stress[4]) < 1.0e-9 &&
                     fabs(result.element_stress[5]) < 1.0e-9,
                 "各向异性壳缩聚矩阵应力应含法向与剪切耦合");
    STRUCT_CHECK(fabs(result.element_strain[0] - 0.091) < 1.0e-9 &&
                     fabs(result.element_strain[1]) < 1.0e-9 &&
                     fabs(result.element_strain[3]) < 1.0e-9,
                 "各向异性壳膜应变应与位移一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 正交各向异性退化为各向同性时与各向同性结果一致。 */
    {
        CcxStaticResult iso_result;
        CcxModel iso_model;
        CcxAnalysisSpec iso_spec;

        snprintf(text, sizeof(text), "%s%s%s", shell_mesh, ortho_material,
                 membrane_step);
        status = run_structure_case("shell_ortho_limit.inp", text, &model,
                                    &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        snprintf(text, sizeof(text), "%s%s%s", shell_mesh,
                 isotropic_material, membrane_step);
        status = run_structure_case("shell_iso_limit.inp", text, &iso_model,
                                    &iso_spec, &iso_result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(max_array_difference(result.displacements,
                                          iso_result.displacements, 12) <
                         1.0e-10 &&
                         fabs(result.element_stress[0] - 100.0) < 1.0e-8 &&
                         fabs(result.element_stress[1] - 30.0) < 1.0e-8 &&
                         fabs(result.element_stress[3]) < 1.0e-9,
                     "退化 ORTHO 壳应与各向同性壳结果一致");
        ccx_static_result_free(&iso_result);
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        ccx_analysis_spec_free(&iso_spec);
        ccx_model_free(&iso_model);
    }

    /* 读取材料并验证 ORTHO/ENGINEERING 各向同性极限刚度一致及壳剪切模量。 */
    status = parse_shell_material(aniso_material, &aniso, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = parse_shell_material(ortho_material, &ortho, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = parse_shell_material(isotropic_material, &isotropic, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_geometry_init(CCX_ELEMENT_S4, quad_unit_coords, 4,
                                     0.1, &geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        CcxMaterial engineering;
        double difference = 0.0;

        status = parse_shell_material(engineering_material, &engineering,
                                      &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = shell_stiffness_difference(&geometry, &ortho, &isotropic,
                                            &difference, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(difference < 1.0e-9,
                     "退化 ORTHO 壳刚度应与各向同性壳刚度一致");
        status = shell_stiffness_difference(&geometry, &engineering,
                                            &isotropic, &difference, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(difference < 1.0e-9,
                     "退化 ENGINEERING 壳刚度应与各向同性壳刚度一致");
    }
    {
        double displacement[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double energy = 0.0;
        double expected;

        for (i = 0; i < 4; ++i) {
            displacement[i * 6 + 2] = quad_unit_coords[i][1] * 0.01;
        }
        status = shell_quadratic_energy(&geometry, &aniso, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        expected = 0.5 * (5.0 / 6.0) * 400.0 * 0.1 * 0.01 * 0.01;
        STRUCT_CHECK(fabs(energy - expected) < 1.0e-10,
                     "各向异性壳横向剪切能应使用 D_xz/D_yz 平均剪切模量");
        status = shell_quadratic_energy(&geometry, &isotropic, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        expected = 0.5 * (5.0 / 6.0) * (1000.0 / 2.6) * 0.1 * 0.01 * 0.01;
        STRUCT_CHECK(fabs(energy - expected) < 1.0e-10,
                     "各向同性壳横向剪切能应保持 G=E/(2(1+nu))");
    }

    /* S8 纯弯曲解析：w=-kx*x^2/2-kxy*x*y, 零剪切。 */
    {
        double displacement[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double energy = 0.0;
        double kx = 0.02;
        double kxy = 0.01;
        double k[3] = {kx, 0.0, 2.0 * kxy};
        double expected = 0.0;

        status = ccx_shell_geometry_init(CCX_ELEMENT_S8, quad_unit_coords, 8,
                                         0.1, &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 8; ++i) {
            double x = quad_unit_coords[i][0];
            double y = quad_unit_coords[i][1];
            displacement[i * 6 + 2] =
                -0.5 * kx * x * x - kxy * x * y;
            displacement[i * 6 + 3] = -kxy * x;
            displacement[i * 6 + 4] = kx * x + kxy * y;
        }
        status = shell_quadratic_energy(&geometry, &aniso, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        expected = 0.5 * (0.1 * 0.1 * 0.1 / 12.0) *
                   (d00 * k[0] * k[0] + 2.0 * d20 * k[0] * k[2] +
                    d22 * k[2] * k[2]);
        STRUCT_CHECK(fabs(energy - expected) < 1.0e-12,
                     "S8 各向异性壳纯弯曲能应与缩聚矩阵解析值一致");
    }

    /* 旋转 30 度壳：结果应力/应变按局部轴旋转且刚度能量一致。 */
    {
        double c = cos(30.0 * 3.14159265358979323846 / 180.0);
        double s = sin(30.0 * 3.14159265358979323846 / 180.0);
        double coordinates[4][3];
        double local_u[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double global_u[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double exx = 0.002;
        double eyy = -0.001;
        double gxy = 0.0005;
        CcxSolidPointResult points[4];
        int point_count = 0;
        double local_stress[3];
        double global_stress[6];
        double global_strain[6];
        double energy = 0.0;
        double expected_energy;

        for (i = 0; i < 4; ++i) {
            double x = quad_unit_coords[i][0];
            double y = quad_unit_coords[i][1];
            coordinates[i][0] = c * x - s * y;
            coordinates[i][1] = s * x + c * y;
            coordinates[i][2] = 0.0;
        }
        status = ccx_shell_geometry_init(
            CCX_ELEMENT_S4, (const double (*)[3])coordinates, 4, 0.1,
            &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 4; ++i) {
            double x = quad_unit_coords[i][0];
            double y = quad_unit_coords[i][1];
            local_u[i * 6 + 0] = exx * x + 0.5 * gxy * y;
            local_u[i * 6 + 1] = eyy * y + 0.5 * gxy * x;
        }
        status = ccx_shell_integration_results(&geometry, &aniso, local_u,
                                               NULL, points, 4, &point_count,
                                               &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(point_count == 4, "S4 壳应输出 4 个面内积分点");
        local_stress[0] = d00 * exx + d10 * eyy + d20 * gxy;
        local_stress[1] = d10 * exx + d11 * eyy + d21 * gxy;
        local_stress[2] = d20 * exx + d21 * eyy + d22 * gxy;
        global_stress[0] = c * c * local_stress[0] +
                           s * s * local_stress[1] -
                           2.0 * c * s * local_stress[2];
        global_stress[1] = s * s * local_stress[0] +
                           c * c * local_stress[1] +
                           2.0 * c * s * local_stress[2];
        global_stress[2] = 0.0;
        global_stress[3] = c * s * (local_stress[0] - local_stress[1]) +
                           (c * c - s * s) * local_stress[2];
        global_stress[4] = 0.0;
        global_stress[5] = 0.0;
        global_strain[0] = c * c * exx + s * s * eyy - c * s * gxy;
        global_strain[1] = s * s * exx + c * c * eyy + c * s * gxy;
        global_strain[2] = 0.0;
        global_strain[3] = 2.0 * c * s * (exx - eyy) +
                           (c * c - s * s) * gxy;
        global_strain[4] = 0.0;
        global_strain[5] = 0.0;
        for (i = 0; i < 6; ++i) {
            STRUCT_CHECK(fabs(points[0].stress[i] - global_stress[i]) <
                             1.0e-9 &&
                             fabs(points[0].strain[i] - global_strain[i]) <
                                 1.0e-9,
                         "旋转壳积分点应力应变应按局部轴变换到整体");
        }
        for (i = 0; i < 4; ++i) {
            double lu = local_u[i * 6 + 0];
            double lv = local_u[i * 6 + 1];
            global_u[i * 6 + 0] = c * lu - s * lv;
            global_u[i * 6 + 1] = s * lu + c * lv;
        }
        status = shell_quadratic_energy(&geometry, &aniso, global_u, &energy,
                                        &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        expected_energy = 0.5 * 0.1 *
            (d00 * exx * exx + 2.0 * d10 * exx * eyy +
             d11 * eyy * eyy +
             2.0 * d20 * exx * gxy + 2.0 * d21 * eyy * gxy +
             d22 * gxy * gxy);
        STRUCT_CHECK(fabs(energy - expected_energy) < 1.0e-10,
                     "旋转壳整体刚度能量应与局部解析应变能一致");
    }

    /* 温度相关 ORTHO 弹性在 T=80 的刚度加倍，位移减半、应力解析。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1346.1538461538462,576.9230769230769,1346.1538461538462,"
             "576.9230769230769,576.9230769230769,1346.1538461538462,"
             "384.6153846153846,384.6153846153846,384.6153846153846,20.\n"
             "2692.3076923076924,1153.8461538461538,2692.3076923076924,"
             "1153.8461538461538,1153.8461538461538,2692.3076923076924,"
             "769.2307692307692,769.2307692307692,769.2307692307692,80.\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,80.\n"
             "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
             "*EQUATION\n2\n2,1,1.,3,1,-1.\n"
             "*STEP\n*STATIC\n"
             "*CLOAD\n2,1,5.\n3,1,5.\n*END STEP\n", shell_mesh);
    status = run_structure_case("shell_ortho_temp_load.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.0455) < 1.0e-9 &&
                     fabs(result.element_stress[0] - 100.0) < 1.0e-7 &&
                     fabs(result.element_stress[1] - 30.0) < 1.0e-7 &&
                     fabs(result.element_stress[3]) < 1.0e-9,
                 "温度相关正交壳应按当前温度弹性矩阵求解与输出应力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向异性弹性 + 各向同性膨胀自由热膨胀：位移 alpha*dT，应力为零。 */
    snprintf(text, sizeof(text),
             "%s%s*EXPANSION\n1e-5\n*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n"
             "0.1\n*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
             "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             shell_mesh, aniso_material);
    status = run_structure_case("shell_aniso_expansion.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[6] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[7] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[10] - 1.0e-3) < 1.0e-12,
                 "各向异性壳各向同性热膨胀位移应均匀");
    for (i = 0; i < 4 * 6; ++i) {
        STRUCT_CHECK(fabs(result.element_stress[i]) < 1.0e-9,
                     "各向异性壳自由热膨胀膜应力应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 静力输出：DAT/FRD 位移与应力数值一致性。 */
    snprintf(text, sizeof(text),
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
             "*EQUATION\n2\n2,1,1.,3,1,-1.\n"
             "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n3,1,5.\n"
             "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS,E\n"
             "*NODE FILE\nU\n*EL FILE\nS,E\n*END STEP\n",
             shell_mesh, aniso_material);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_structure_case("shell_aniso_output.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        char base[1024];
        char dat_path[1040];
        char frd_path[1040];
        double values[6];
        double value;

        snprintf(base, sizeof(base), "%s/shell_aniso_output",
                 g_struct_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        STRUCT_CHECK(read_dat_displacement(dat_path, 2, values) == 1 &&
                         fabs(values[0] - 0.091) < 1.0e-5,
                     "DAT 位移块应与膜拉伸解析位移一致");
        STRUCT_CHECK(read_dat_stress(dat_path, 1, values) == 1 &&
                         fabs(values[0] - 100.0) < 1.0e-4 &&
                         fabs(values[1] - 30.0) < 1.0e-4 &&
                         fabs(values[3] - 7.54) < 1.0e-4,
                     "DAT 应力块应含缩聚矩阵膜应力与耦合项");
        STRUCT_CHECK(read_frd_value(frd_path, "DISP", 2, 0, &value) == 1 &&
                         fabs(value - 0.091) < 1.0e-5,
                     "FRD DISP 应与 DAT 位移一致");
        STRUCT_CHECK(read_frd_value(frd_path, "STRESS", 2, 0, &value) == 1 &&
                         fabs(value - 100.0) < 1.0e-4 &&
                         read_frd_value(frd_path, "STRESS", 2, 1, &value) ==
                             1 &&
                         fabs(value - 30.0) < 1.0e-4 &&
                         read_frd_value(frd_path, "STRESS", 2, 3, &value) ==
                             1 &&
                         fabs(value - 7.54) < 1.0e-4,
                     "FRD STRESS 应与解析缩聚矩阵应力一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面壳各向异性/正交各向异性热膨胀：自由膨胀解析位移、约束热应力、
 * 剪切热膨胀 αxy、温度相关正交膨胀 secant、拒绝边界与 DAT/FRD 数值输出。
 */
void test_shell_anisotropic_expansion(void)
{
    static const char *const ortho_exp =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    static const char *const aniso_exp =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ANISO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,4e-6,0.,0.\n";
    static const char *const temp_ortho_exp =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,0.\n2e-5,4e-5,6e-5,100.\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxMaterial material;
    CcxShellGeometry geometry;
    CcxError error;
    char text[8192];
    int status;
    int i;

    /* 正交膨胀自由热膨胀：位移等于 alpha*DeltaT*坐标，应力为零。 */
    snprintf(text, sizeof(text),
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
             "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             shell_mesh, ortho_exp);
    status = run_structure_case("shell_ortho_exp_free.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[6] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[7] - 2.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[10] - 2.0e-3) < 1.0e-12,
                 "壳正交膨胀自由热膨胀位移应等于 alpha*T*坐标");
    STRUCT_CHECK(fabs(result.element_strain[0] - 1.0e-3) < 1.0e-10 &&
                     fabs(result.element_strain[1] - 2.0e-3) < 1.0e-10 &&
                     fabs(result.element_strain[3]) < 1.0e-10,
                 "壳正交膨胀积分点总膜应变应与热应变一致");
    for (i = 0; i < 4 * 6; ++i) {
        STRUCT_CHECK(fabs(result.element_stress[i]) < 1.0e-9,
                     "壳正交自由热膨胀膜应力应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向异性膨胀全约束热应力（含 alpha_xy 工程剪应变），并核对 DAT/FRD。 */
    snprintf(text, sizeof(text),
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
             "*BOUNDARY\nNALL,1,6\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
             "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS,E\n"
             "*NODE FILE\nU\n*EL FILE\nS,E\n*END STEP\n",
             shell_mesh, aniso_exp);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_structure_case("shell_aniso_exp_clamped.inp", text,
                                  &model, &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        static const double d11 = 1098.901098901099;
        static const double d12 = 329.6703296703297;
        static const double g = 384.61538461538464;
        double sxx = -(d11 * 1.0e-3 + d12 * 2.0e-3);
        double syy = -(d12 * 1.0e-3 + d11 * 2.0e-3);
        double sxy = -g * 4.0e-4;
        char base[1024];
        char dat_path[1040];
        char frd_path[1040];
        double values[6];
        double value;

        STRUCT_CHECK(fabs(result.element_stress[0] - sxx) < 1.0e-9 &&
                         fabs(result.element_stress[1] - syy) < 1.0e-9 &&
                         fabs(result.element_stress[3] - sxy) < 1.0e-9,
                     "壳各向异性约束热应力应含 alpha_xy 剪应力");
        snprintf(base, sizeof(base), "%s/shell_aniso_exp_clamped",
                 g_struct_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        STRUCT_CHECK(read_dat_displacement(dat_path, 1, values) == 1 &&
                         fabs(values[0]) < 1.0e-10,
                     "DAT 全约束壳热膨胀位移应为零");
        STRUCT_CHECK(read_dat_stress(dat_path, 1, values) == 1 &&
                         fabs(values[0] - sxx) < 1.0e-6 &&
                         fabs(values[1] - syy) < 1.0e-6 &&
                         fabs(values[3] - sxy) < 1.0e-6,
                     "DAT 壳热应力应含法向与 alpha_xy 剪应力");
        STRUCT_CHECK(read_frd_value(frd_path, "STRESS", 1, 0, &value) == 1 &&
                         fabs(value - sxx) < 1.0e-4 &&
                         read_frd_value(frd_path, "STRESS", 1, 1, &value) ==
                             1 &&
                         fabs(value - syy) < 1.0e-4 &&
                         read_frd_value(frd_path, "STRESS", 1, 3, &value) ==
                             1 &&
                         fabs(value - sxy) < 1.0e-4,
                     "FRD 壳热应力应与解析约束热应力一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 直接积分点结果：给定热膨胀总应变场，应力归零且应变输出含 gamma_xy。 */
    status = parse_shell_material(aniso_exp, &material, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_geometry_init(CCX_ELEMENT_S4, quad_unit_coords, 4,
                                     0.1, &geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        double local_u[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double delta_t[4] = {100.0, 100.0, 100.0, 100.0};
        CcxSolidPointResult points[4];
        int point_count = 0;

        for (i = 0; i < 4; ++i) {
            double x = quad_unit_coords[i][0];
            double y = quad_unit_coords[i][1];
            local_u[i * 6 + 0] = 1.0e-3 * x + 0.5 * 4.0e-4 * y;
            local_u[i * 6 + 1] = 2.0e-3 * y + 0.5 * 4.0e-4 * x;
        }
        status = ccx_shell_integration_results(&geometry, &material, local_u,
                                               delta_t, points, 4,
                                               &point_count, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(point_count == 4 &&
                         fabs(points[0].strain[0] - 1.0e-3) < 1.0e-9 &&
                         fabs(points[0].strain[1] - 2.0e-3) < 1.0e-9 &&
                         fabs(points[0].strain[3] - 4.0e-4) < 1.0e-9,
                     "壳积分点总膜应变应保留工程剪热应变 gamma_xy");
        for (i = 0; i < 6; ++i) {
            STRUCT_CHECK(fabs(points[0].stress[i]) < 1.0e-9,
                         "给定热膨胀总应变场时壳积分点应力应为零");
        }
    }

    /* 温度相关正交膨胀（50->100）按 secant 热应变自由膨胀。 */
    snprintf(text, sizeof(text),
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,50.\n"
             "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             shell_mesh, temp_ortho_exp);
    status = run_structure_case("shell_temp_ortho_exp_free.inp", text,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 1.25e-3) < 1.0e-12 &&
                     fabs(result.displacements[7] - 2.5e-3) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-9 &&
                     fabs(result.element_stress[1]) < 1.0e-9,
                 "壳温度相关正交膨胀应按 secant 热应变自由膨胀");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 拒绝边界：壳 ORTHO 膨胀 + NLGEOM；桁架 ORTHO 膨胀仍拒绝。 */
    snprintf(text, sizeof(text),
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             shell_mesh, ortho_exp);
    STRUCT_CHECK(expect_structure_parse_failure(
                     "shell_ortho_exp_nlgeom.inp", text, "线性静力"),
                 "壳正交各向异性膨胀与 NLGEOM 组合应保持拒绝");
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n");
    STRUCT_CHECK(expect_structure_parse_failure(
                     "truss_ortho_exp.inp", text, "只支持实体单元"),
                 "桁架各向异性热膨胀应保持拒绝");
}
