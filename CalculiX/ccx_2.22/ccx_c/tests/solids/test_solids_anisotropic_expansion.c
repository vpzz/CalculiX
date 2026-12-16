#include "test_solids_common.h"
#include "output.h"

/*
 * 三维实体各向异性热膨胀测试：全部 8 种实体自由膨胀、约束热应力解析、
 * 各向异性/正交/工程弹性组合、矩形与分布材料方向旋转、圆柱逐积分点方向、
 * 温度相关材料与 ZERO、DAT/FRD 输出数值以及组合拒绝。
 */

/*
 * 返回指定三维实体类型的标准节点坐标表。
 * type：实体类型；count：输出节点数。返回值：坐标表首地址。
 */
static const double *expansion_3d_coordinates(CcxElementType type, int *count)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(type);

    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 3) {
        *count = 0;
        return NULL;
    }
    *count = info->node_count;
    switch (type) {
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D10:
        return &tet_unit_coords[0][0];
    case CCX_ELEMENT_C3D6:
        return &wedge6_coords[0][0];
    case CCX_ELEMENT_C3D15:
        return &wedge15_coords[0][0];
    default:
        return &hex_unit_coords[0][0];
    }
}

/*
 * 构造指定三维实体类型的温度膨胀输入文本。
 * type：实体类型；material_block：材料定义文本；fixed_all：1 表示全部节点
 * 固定，0 表示仅约束刚体模态；output：1 表示添加节点/单元打印和文件输出；
 * buffer、size：输出缓冲区及容量。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_3d_expansion_input(CcxElementType type,
                                    const char *material_block,
                                    const char *orientation_block,
                                    const char *section_block, int fixed_all,
                                    const double *strain, int output,
                                    char *buffer, size_t size)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(type);
    const double *coords;
    const char *output_text = output
                                  ? "*NODE PRINT,NSET=NALL\nU,RF\n"
                                    "*EL PRINT,ELSET=EALL\nS,E\n"
                                    "*NODE FILE\nU\n*EL FILE\nS,E\n"
                                  : "";
    const char *section_text = (section_block != NULL)
                                   ? section_block
                                   : "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";
    const char *orient_text = (orientation_block != NULL)
                                  ? orientation_block
                                  : "";
    char nodes[2048];
    char boundary[8192];
    size_t used = 0;
    int node_count;
    int i;
    int n0 = -1;
    int n1 = -1;
    int n2 = -1;
    int length;

    coords = expansion_3d_coordinates(type, &node_count);
    if (info == NULL || coords == NULL) {
        return 0;
    }
    used += (size_t)snprintf(nodes + used, sizeof(nodes) - used,
                             "*NODE,NSET=NALL\n");
    for (i = 0; i < node_count; ++i) {
        double x = coords[i * 3];
        double y = coords[i * 3 + 1];
        double z = coords[i * 3 + 2];
        used += (size_t)snprintf(nodes + used, sizeof(nodes) - used,
                                 "%d,%.17g,%.17g,%.17g\n", i + 1, x, y, z);
        if (fabs(x) < 1.0e-12 && fabs(y) < 1.0e-12 && fabs(z) < 1.0e-12) {
            n0 = i + 1;
        } else if (fabs(x - 1.0) < 1.0e-12 && fabs(y) < 1.0e-12 &&
                   fabs(z) < 1.0e-12) {
            n1 = i + 1;
        } else if (fabs(x) < 1.0e-12 && fabs(y - 1.0) < 1.0e-12 &&
                   fabs(z) < 1.0e-12) {
            n2 = i + 1;
        }
    }
    if (n0 < 0 || n1 < 0 || n2 < 0) {
        return 0;
    }
    if (fixed_all) {
        snprintf(boundary, sizeof(boundary), "*BOUNDARY\nNALL,1,3\n");
    } else {
        size_t bpos = 0;
        if (strain == NULL) {
            return 0;
        }
        bpos += (size_t)snprintf(boundary + bpos, sizeof(boundary) - bpos,
                                 "*BOUNDARY\n");
        /* 固定刚体模态，并给定与均匀热应变张量一致的约束节点位移。 */
        bpos += (size_t)snprintf(
            boundary + bpos, sizeof(boundary) - bpos,
            "%d,1,3\n%d,2,2,%.17g\n%d,3,3,%.17g\n%d,3,3,%.17g\n", n0,
            n1, strain[3], n1, strain[6], n2, strain[7]);
        if (type == CCX_ELEMENT_C3D20R) {
            /* 减缩 20 节点单单元含未受控沙漏零能模态，额外在坐标平面上
             * 给定与热应变场一致的位移以消除刚体/沙漏不定性。 */
            for (i = 0; i < node_count; ++i) {
                double x = coords[i * 3];
                double y = coords[i * 3 + 1];
                double z = coords[i * 3 + 2];
                double u[3];
                int row;
                if (!(fabs(x) < 1.0e-12 || fabs(y) < 1.0e-12 ||
                      fabs(z) < 1.0e-12)) {
                    continue;
                }
                for (row = 0; row < 3; ++row) {
                    u[row] = strain[row * 3 + 0] * x +
                             strain[row * 3 + 1] * y +
                             strain[row * 3 + 2] * z;
                }
                bpos += (size_t)snprintf(
                    boundary + bpos, sizeof(boundary) - bpos,
                    "%d,1,1,%.17g\n%d,2,2,%.17g\n%d,3,3,%.17g\n", i + 1,
                    u[0], i + 1, u[1], i + 1, u[2]);
            }
        }
    }
    length = snprintf(buffer, size,
                      "%s*ELEMENT,TYPE=%s,ELSET=EALL\n1", nodes, info->name);
    if (length < 0 || (size_t)length >= size) {
        return 0;
    }
    used = (size_t)length;
    for (i = 0; i < node_count; ++i) {
        used += (size_t)snprintf(buffer + used, size - used, ",%d", i + 1);
    }
    if (used >= size) {
        return 0;
    }
    length = snprintf(buffer + used, size - used,
                      "\n%s%s%s%s*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                      "%s*END STEP\n",
                      material_block, orient_text, section_text, boundary,
                      output_text);
    if (length < 0 || used + (size_t)length >= size) {
        return 0;
    }
    return 1;
}

/*
 * 检查给定三维实体类型在均匀温升下 ORTHO 与 ANISO 自由膨胀位移与零应力。
 */
static void check_3d_free_type(CcxElementType type, const char *tag)
{
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *ortho_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    const char *aniso_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ANISO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,4e-6,5e-6,6e-6\n";
    double delta_temperature = 100.0;
    double alpha[6];
    int pass;
    int status;

    for (pass = 0; pass < 2; ++pass) {
        int i;
        double max_disp = 0.0;
        double max_stress = 0.0;

        if (pass == 0) {
            alpha[0] = alpha[1] = alpha[2] = 0.0;
            alpha[0] = 1e-5; alpha[1] = 2e-5; alpha[2] = 3e-5;
            alpha[3] = alpha[4] = alpha[5] = 0.0;
        } else {
            alpha[0] = 1e-5; alpha[1] = 2e-5; alpha[2] = 3e-5;
            alpha[3] = 4e-6; alpha[4] = 5e-6; alpha[5] = 6e-6;
        }
        {
            double e[3][3];
            int row;
            int col;
            for (row = 0; row < 3; ++row) {
                for (col = 0; col < 3; ++col) {
                    e[row][col] = 0.0;
                }
            }
            e[0][0] = alpha[0] * delta_temperature;
            e[1][1] = alpha[1] * delta_temperature;
            e[2][2] = alpha[2] * delta_temperature;
            e[0][1] = e[1][0] = 0.5 * alpha[3] * delta_temperature;
            e[0][2] = e[2][0] = 0.5 * alpha[4] * delta_temperature;
            e[1][2] = e[2][1] = 0.5 * alpha[5] * delta_temperature;
            SOLID_REQUIRE(build_3d_expansion_input(
                              type,
                              pass == 0 ? ortho_material : aniso_material,
                              NULL, NULL, 0, (const double *)e, 0, text, sizeof(text)),
                          "构造三维自由膨胀输入失败");
        }
        snprintf(name, sizeof(name), "aniso3d_free_%s_%d.inp", tag, pass);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case(name, text, &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < model.node_count; ++i) {
            double x = model.nodes[i].xyz[0];
            double y = model.nodes[i].xyz[1];
            double z = model.nodes[i].xyz[2];
            double exx = alpha[0] * delta_temperature;
            double eyy = alpha[1] * delta_temperature;
            double ezz = alpha[2] * delta_temperature;
            double exy = 0.5 * alpha[3] * delta_temperature;
            double exz = 0.5 * alpha[4] * delta_temperature;
            double eyz = 0.5 * alpha[5] * delta_temperature;
            double ux = exx * x + exy * y + exz * z;
            double uy = exy * x + eyy * y + eyz * z;
            double uz = exz * x + eyz * y + ezz * z;
            double d = fmax(fabs(result.displacements[i * 3] - ux),
                            fmax(fabs(result.displacements[i * 3 + 1] - uy),
                                 fabs(result.displacements[i * 3 + 2] - uz)));
            if (d > max_disp) {
                max_disp = d;
            }
        }
        for (i = 0; i < result.element_ip_count[0] * 6; ++i) {
            double value = fabs(result.element_stress[i]);
            if (value > max_stress) {
                max_stress = value;
            }
        }
        SOLID_CHECK(max_disp < 1.0e-11,
                    pass == 0 ? "三维 ORTHO 自由热膨胀位移错误"
                              : "三维 ANISO 自由热膨胀位移错误");
        SOLID_CHECK(max_stress < 1.0e-6,
                    pass == 0 ? "三维 ORTHO 自由热膨胀应力应接近零"
                              : "三维 ANISO 自由热膨胀应力应接近零");
        SOLID_CHECK(result.max_free_residual < 1.0e-8,
                    "三维各向异性自由热膨胀残差过大");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查全部 8 种三维实体单元的 ORTHO/ANISO 自由热膨胀。
 */
void test_3d_anisotropic_free_expansion_types(void)
{
    static const CcxElementType types[8] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    int i;

    for (i = 0; i < 8; ++i) {
        check_3d_free_type(types[i], ccx_element_type_info(types[i])->name);
    }
}

/*
 * 检查三维 C3D8 约束热应力的解析值，覆盖各向同性/正交/各向异性弹性和
 * 各向同性/ORTHO/ANISO 膨胀组合。
 */
void test_3d_anisotropic_constrained_stress(void)
{
    static const char *const iso_ortho =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=10.\n1e-5,2e-5,3e-5\n";
    static const char *const ortho_ortho =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,300.,2000.,200.,250.,3000.,400.,500.,600.\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    static const char *const aniso_diag =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000.,0.,2000.,0.,0.,3000.,0.,0.,0.,400.,0.,0.,0.,0.,500.,"
        "0.,0.,0.,0.,0.,600.\n"
        "*EXPANSION,TYPE=ANISO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,4e-6,5e-6,6e-6\n";
    static const char *const iso_iso_exp =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ISO,ZERO=0.\n1e-5\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double delta_temperature;
    double lambda;
    double shear;
    double expected[6];
    int i;
    int status;

    /* 各向同性弹性 + ORTHO 膨胀、ZERO 与初始温度 10、节点目标 110。 */
    {
        double a1 = 1e-5;
        double a2 = 2e-5;
        double a3 = 3e-5;
        double max_err = 0.0;

        SOLID_REQUIRE(build_3d_expansion_input(
                          CCX_ELEMENT_C3D8, iso_ortho, NULL, NULL, 1, NULL,
                          0, text, sizeof(text)),
                      "构造约束 ORTHO 输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso3d_constrained_iso_ortho.inp", text,
                                  &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        delta_temperature = 100.0;
        lambda = 1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 2.0 * 0.3));
        shear = 1000.0 / (2.0 * (1.0 + 0.3));
        expected[0] = -((lambda + 2.0 * shear) * a1 + lambda * a2 +
                        lambda * a3) *
                      delta_temperature;
        expected[1] = -(lambda * a1 + (lambda + 2.0 * shear) * a2 +
                        lambda * a3) *
                      delta_temperature;
        expected[2] = -(lambda * a1 + lambda * a2 +
                        (lambda + 2.0 * shear) * a3) *
                      delta_temperature;
        expected[3] = expected[4] = expected[5] = 0.0;
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            int c;
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected[c]);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
        }
        SOLID_CHECK(max_err < 1.0e-8,
                    "各向同性弹性+ORTHO 膨胀约束热应力应等于解析公式");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 正交各向异性弹性 + ORTHO 膨胀约束热应力。 */
    {
        double d[6][6];
        double max_err = 0.0;

        memset(d, 0, sizeof(d));
        d[0][0] = 1000.0; d[0][1] = 300.0; d[0][2] = 200.0;
        d[1][0] = 300.0; d[1][1] = 2000.0; d[1][2] = 250.0;
        d[2][0] = 200.0; d[2][1] = 250.0; d[2][2] = 3000.0;
        SOLID_REQUIRE(build_3d_expansion_input(
                          CCX_ELEMENT_C3D8, ortho_ortho, NULL, NULL, 1,
                          NULL, 0, text, sizeof(text)),
                      "构造正交弹性约束输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso3d_constrained_ortho.inp", text,
                                  &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        delta_temperature = 100.0;
        expected[0] = -(d[0][0] * 1e-5 + d[0][1] * 2e-5 + d[0][2] * 3e-5) *
                      delta_temperature;
        expected[1] = -(d[1][0] * 1e-5 + d[1][1] * 2e-5 + d[1][2] * 3e-5) *
                      delta_temperature;
        expected[2] = -(d[2][0] * 1e-5 + d[2][1] * 2e-5 + d[2][2] * 3e-5) *
                      delta_temperature;
        expected[3] = expected[4] = expected[5] = 0.0;
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            int c;
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected[c]);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
        }
        SOLID_CHECK(max_err < 1.0e-8,
                    "正交各向异性弹性+ORTHO 膨胀约束热应力解析错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 一般各向异性对角弹性 + ANISO 膨胀（含工程剪应变系数）。 */
    {
        double max_err = 0.0;
        SOLID_REQUIRE(build_3d_expansion_input(
                          CCX_ELEMENT_C3D8, aniso_diag, NULL, NULL, 1,
                          NULL, 0, text, sizeof(text)),
                      "构造各向异性弹性约束输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso3d_constrained_aniso.inp", text,
                                  &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        expected[0] = -1000.0 * 1e-5 * 100.0;
        expected[1] = -2000.0 * 2e-5 * 100.0;
        expected[2] = -3000.0 * 3e-5 * 100.0;
        expected[3] = -400.0 * 4e-6 * 100.0;
        expected[4] = -500.0 * 5e-6 * 100.0;
        expected[5] = -600.0 * 6e-6 * 100.0;
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            int c;
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected[c]);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
        }
        SOLID_CHECK(max_err < 1.0e-8,
                    "各向异性弹性+ANISO 膨胀约束热应力解析错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 原有各向同性 ISO 膨胀回归。 */
    {
        double max_err = 0.0;
        SOLID_REQUIRE(build_3d_expansion_input(
                          CCX_ELEMENT_C3D8, iso_iso_exp, NULL, NULL, 1,
                          NULL, 0, text, sizeof(text)),
                      "构造 ISO 回归输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso3d_constrained_iso_regression.inp",
                                  text, &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        lambda = 1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 2.0 * 0.3));
        shear = 1000.0 / (2.0 * (1.0 + 0.3));
        expected[0] = expected[1] = expected[2] =
            -((lambda + 2.0 * shear) + 2.0 * lambda) * 1e-5 * 100.0;
        expected[3] = expected[4] = expected[5] = 0.0;
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            int c;
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected[c]);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
        }
        SOLID_CHECK(max_err < 1.0e-8,
                    "各向同性 ISO 膨胀约束热应力回归错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查矩形 90/45 度与额外旋转方向下 ORTHO 膨胀自由位移与解析旋转一致，
 * 以及分布方向逐单元结果与直接截面等价。
 */
void test_3d_orientation_thermal_rotation(void)
{
    static const char *const material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E2\n2,5,6,7,8,9,10,11,12\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*ELSET,ELSET=EALL\n1,2\n";
    static const char *const direct_sections =
        "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n"
        "*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M,ORIENTATION=OR1\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M,ORIENTATION=OR2\n";
    static const char *const distribution_sections =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "E2,0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M,ORIENTATION=OR\n";
    static const char *const bottom_fixed_step =
        "*BOUNDARY\nBOT,1,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxModel reference;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference_result;
    CcxError error;
    double alpha1 = 1e-5;
    double alpha2 = 2e-5;
    double alpha3 = 3e-5;
    double dt = 100.0;
    int i;
    int status;

    /* 90 度方向：局部 1->整体 z、局部 2->整体 x、局部 3->整体 y。 */
    {
        double e[3][3] = {{0}};
        double omat90[] = {0};
        const char *ori90 = "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n";
        const char *sec90 =
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M,ORIENTATION=OR\n";
        (void)omat90;
        e[0][0] = alpha2 * dt;
        e[1][1] = alpha3 * dt;
        e[2][2] = alpha1 * dt;
        SOLID_REQUIRE(build_3d_expansion_input(
                          CCX_ELEMENT_C3D8, material, ori90, sec90, 0,
                          (const double *)e, 0, text, sizeof(text)),
                      "构造 90 度方向输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso3d_orient90.inp", text, &model,
                                  &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        {
            double max_diff = 0.0;
            for (i = 0; i < model.node_count; ++i) {
                double x = model.nodes[i].xyz[0];
                double y = model.nodes[i].xyz[1];
                double z = model.nodes[i].xyz[2];
                double ux = e[0][0] * x + e[0][1] * y + e[0][2] * z;
                double uy = e[1][0] * x + e[1][1] * y + e[1][2] * z;
                double uz = e[2][0] * x + e[2][1] * y + e[2][2] * z;
                double d = fmax(fabs(result.displacements[i * 3] - ux),
                                fmax(fabs(result.displacements[i * 3 + 1] -
                                          uy),
                                     fabs(result.displacements[i * 3 + 2] -
                                          uz)));
                if (d > max_diff) {
                    max_diff = d;
                }
            }
            SOLID_CHECK(max_diff < 1.0e-11,
                        "90 度矩形方向 ORTHO 热膨胀位移应与解析旋转一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 45 度方向：整体 xy 正应变平均，工程剪为 α1-α2 乘温差。 */
    {
        double e[3][3] = {{0}};
        const char *ori45 =
            "*ORIENTATION,NAME=OR\n1.,1.,0.,-1.,1.,0.\n";
        const char *sec45 =
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M,ORIENTATION=OR\n";
        e[0][0] = 0.5 * (alpha1 + alpha2) * dt;
        e[1][1] = e[0][0];
        e[0][1] = e[1][0] = 0.5 * (alpha1 - alpha2) * dt;
        e[2][2] = alpha3 * dt;
        SOLID_REQUIRE(build_3d_expansion_input(
                          CCX_ELEMENT_C3D8, material, ori45, sec45, 0,
                          (const double *)e, 0, text, sizeof(text)),
                      "构造 45 度方向输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso3d_orient45.inp", text, &model,
                                  &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        {
            double max_diff = 0.0;
            for (i = 0; i < model.node_count; ++i) {
                double x = model.nodes[i].xyz[0];
                double y = model.nodes[i].xyz[1];
                double z = model.nodes[i].xyz[2];
                double ux = e[0][0] * x + e[0][1] * y;
                double uy = e[1][0] * x + e[1][1] * y;
                double uz = e[2][2] * z;
                double d = fmax(fabs(result.displacements[i * 3] - ux),
                                fmax(fabs(result.displacements[i * 3 + 1] -
                                          uy),
                                     fabs(result.displacements[i * 3 + 2] -
                                          uz)));
                if (d > max_diff) {
                    max_diff = d;
                }
            }
            SOLID_CHECK(max_diff < 1.0e-11,
                        "45 度矩形方向 ORTHO 热膨胀位移应与解析旋转一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 基础方向附加绕局部 3 轴 90 度旋转：整体 x 得 a2，y 得 a1，z 得 a3。 */
    {
        double e[3][3] = {{0}};
        const char *ori_extra =
            "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n3,90.\n";
        const char *sec_extra =
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M,ORIENTATION=OR\n";
        e[0][0] = alpha2 * dt;
        e[1][1] = alpha1 * dt;
        e[2][2] = alpha3 * dt;
        SOLID_REQUIRE(build_3d_expansion_input(
                          CCX_ELEMENT_C3D8, material, ori_extra, sec_extra,
                          0, (const double *)e, 0, text, sizeof(text)),
                      "构造附加旋转方向输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso3d_orient_extra.inp", text, &model,
                                  &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        {
            double max_diff = 0.0;
            for (i = 0; i < model.node_count; ++i) {
                double x = model.nodes[i].xyz[0];
                double y = model.nodes[i].xyz[1];
                double z = model.nodes[i].xyz[2];
                double ux = e[0][0] * x;
                double uy = e[1][1] * y;
                double uz = e[2][2] * z;
                double d = fmax(fabs(result.displacements[i * 3] - ux),
                                fmax(fabs(result.displacements[i * 3 + 1] -
                                          uy),
                                     fabs(result.displacements[i * 3 + 2] -
                                          uz)));
                if (d > max_diff) {
                    max_diff = d;
                }
            }
            SOLID_CHECK(max_diff < 1.0e-11,
                        "附加旋转方向 ORTHO 热膨胀位移应与解析旋转一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 分布方向逐单元覆盖与直接方向截面结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             direct_sections, bottom_fixed_step);
    ccx_error_init(&error);
    ccx_model_init(&reference);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference_result);
    status = parse_solid_case("aniso3d_dist_ref.inp", text, &reference,
                              &reference_spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&reference, &reference_spec,
                                &reference_result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&reference);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             distribution_sections, bottom_fixed_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso3d_dist.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    {
        double max_disp = 0.0;
        double max_stress = 0.0;
        for (i = 0; i < model.node_count * 3; ++i) {
            double diff = fabs(result.displacements[i] -
                               reference_result.displacements[i]);
            if (diff > max_disp) {
                max_disp = diff;
            }
        }
        for (i = 0; i < 2 * 8 * 6; ++i) {
            double diff = fabs(result.element_stress[i] -
                               reference_result.element_stress[i]);
            if (diff > max_stress) {
                max_stress = diff;
            }
        }
        SOLID_CHECK(max_disp < 1.0e-10,
                    "分布方向热膨胀位移应与直接方向截面一致");
        SOLID_CHECK(max_stress < 1.0e-8,
                    "分布方向热膨胀应力应与直接方向截面一致");
    }
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference_result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查圆柱方向逐积分点热应变旋转：全固定单元积分点应力与独立圆柱解析
 * 张量旋转公式一致。
 */
void test_3d_cylindrical_thermal_rotation(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,1,0,1\n6,2,0,1\n7,2,1,1\n8,1,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n"
        "*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n0.,0.,0.,0.,0.,1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M,ORIENTATION=CYL\n"
        "*BOUNDARY\nNALL,1,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxSolidGeometry geometry;
    CcxError error;
    const CcxQuadratureRule *rule;
    double coordinate_table[8][3];
    double origin[3] = {0.0, 0.0, 0.0};
    double direction[3] = {0.0, 0.0, 1.0};
    double lambda;
    double shear;
    double a1 = 1e-5;
    double a2 = 2e-5;
    double a3 = 3e-5;
    double dt = 100.0;
    double max_err = 0.0;
    int i;
    int p;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso3d_cylindrical.inp", input, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        coordinate_table[i][0] = model.nodes[i].xyz[0];
        coordinate_table[i][1] = model.nodes[i].xyz[1];
        coordinate_table[i][2] = model.nodes[i].xyz[2];
    }
    status = ccx_solid_geometry_init(
        CCX_ELEMENT_C3D8, (const double (*)[3])coordinate_table, 8, 1.0,
        &geometry, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, origin, direction, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    rule = ccx_solid_quadrature(CCX_ELEMENT_C3D8);
    SOLID_REQUIRE(rule != NULL && rule->point_count == 8,
                  "C3D8 积分规则错误");
    lambda = 1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 2.0 * 0.3));
    shear = 1000.0 / (2.0 * (1.0 + 0.3));
    for (p = 0; p < rule->point_count; ++p) {
        CcxSolidShape shape;
        double px = 0.0;
        double py = 0.0;
        double radius;
        double er[3];
        double et[3];
        double ez[3];
        double values[3] = {a1 * dt, a2 * dt, a3 * dt};
        double evec[3][3];
        double tensor[3][3];
        double stress[6];
        int row;
        int col;
        int c;

        status = ccx_solid_shape_evaluate(&geometry, &rule->points[p],
                                          &shape, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 8; ++i) {
            px += shape.shape[i] * coordinate_table[i][0];
            py += shape.shape[i] * coordinate_table[i][1];
        }
        radius = sqrt(px * px + py * py);
        er[0] = px / radius; er[1] = py / radius; er[2] = 0.0;
        et[0] = -py / radius; et[1] = px / radius; et[2] = 0.0;
        ez[0] = 0.0; ez[1] = 0.0; ez[2] = 1.0;
        for (row = 0; row < 3; ++row) {
            evec[0][row] = er[row];
            evec[1][row] = et[row];
            evec[2][row] = ez[row];
        }
        for (row = 0; row < 3; ++row) {
            for (col = 0; col < 3; ++col) {
                double sum;
                sum = evec[0][row] * evec[0][col] * values[0] +
                      evec[1][row] * evec[1][col] * values[1] +
                      evec[2][row] * evec[2][col] * values[2];
                tensor[row][col] = sum;
            }
        }
        {
            double trace = tensor[0][0] + tensor[1][1] + tensor[2][2];
            stress[0] = -(lambda * trace + 2.0 * shear * tensor[0][0]);
            stress[1] = -(lambda * trace + 2.0 * shear * tensor[1][1]);
            stress[2] = -(lambda * trace + 2.0 * shear * tensor[2][2]);
            stress[3] = -2.0 * shear * tensor[0][1];
            stress[4] = -2.0 * shear * tensor[0][2];
            stress[5] = -2.0 * shear * tensor[1][2];
        }
        for (c = 0; c < 6; ++c) {
            double diff = fabs(result.element_stress[p * 6 + c] - stress[c]);
            if (diff > max_err) {
                max_err = diff;
            }
        }
    }
    SOLID_CHECK(max_err < 1.0e-8,
                "圆柱逐积分点方向热应变旋转应力应与解析值一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 读取 .dat 文件中首个应力数据行的六个分量。
 * path：dat 文件路径；values：输出六分量。返回值：成功返回 1。
 */
static int read_dat_first_stress(const char *path, double values[6])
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
                       &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 8) {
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
 * 读取 FRD 文件指定块中某节点某分量值。
 * path：frd 文件路径；block：块名；node_id：节点号；component：分量号；
 * value：输出值。返回值：成功返回 1。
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
            if (sscanf(line + 3, "%31s", name) == 1 &&
                strcmp(name, block) == 0) {
                in_block = 1;
            } else {
                in_block = 0;
            }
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
 * 检查温度相关 ORTHO/ANISO 膨胀与温度相关弹性矩阵、ZERO 以及 DAT/FRD 输出。
 */
void test_3d_anisotropic_temperature_and_output(void)
{
    static const char *const temp_ortho_mat =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,0.\n2e-5,4e-5,6e-5,100.\n";
    static const char *const temp_ortho_elastic =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600,0.\n"
        "2000,600,4000,400,500,6000,800,1000,1200,100.\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,0.\n2e-5,4e-5,6e-5,100.\n";
    static const char *const output_mat =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    char text[8192];
    char base[1024];
    char dat_path[2048];
    char frd_path[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double eps[3];
    double d0[6][6];
    double d1[6][6];
    double dm[6][6];
    double expected[6];
    double max_disp;
    double max_stress;
    double dat_stress[6];
    double frd_value = 0.0;
    int i;
    int status;

    /* 自由温度相关膨胀：T 20->50，ZERO=0，ORTHO 两温度点插值 secant。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
             "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n3,3,3\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,50.\n*END STEP\n",
             temp_ortho_mat);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso3d_temp_free.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    eps[0] = 1.5e-5 * 50.0 - 1.2e-5 * 20.0;
    eps[1] = 3.0e-5 * 50.0 - 2.4e-5 * 20.0;
    eps[2] = 4.5e-5 * 50.0 - 3.6e-5 * 20.0;
    max_disp = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        double d = fmax(fabs(result.displacements[i * 3] -
                             eps[0] * model.nodes[i].xyz[0]),
                        fmax(fabs(result.displacements[i * 3 + 1] -
                                  eps[1] * model.nodes[i].xyz[1]),
                             fabs(result.displacements[i * 3 + 2] -
                                  eps[2] * model.nodes[i].xyz[2])));
        if (d > max_disp) {
            max_disp = d;
        }
    }
    SOLID_CHECK(max_disp < 1.0e-11,
                "温度相关 ORTHO 自由热膨胀位移应按 secant 解析");
    max_stress = 0.0;
    for (i = 0; i < result.element_ip_count[0] * 6; ++i) {
        double value = fabs(result.element_stress[i]);
        if (value > max_stress) {
            max_stress = value;
        }
    }
    SOLID_CHECK(max_stress < 1.0e-6,
                "温度相关 ORTHO 自由热膨胀应力应接近零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 全固定温度相关正交弹性 + 温度相关 ORTHO 膨胀解析应力。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
             "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
             "*BOUNDARY\nNALL,1,3\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,50.\n*END STEP\n",
             temp_ortho_elastic);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso3d_temp_constrained.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(d0, 0, sizeof(d0));
    memset(d1, 0, sizeof(d1));
    d0[0][0] = 1000.0; d0[0][1] = 300.0; d0[0][2] = 200.0;
    d0[1][0] = 300.0; d0[1][1] = 2000.0; d0[1][2] = 250.0;
    d0[2][0] = 200.0; d0[2][1] = 250.0; d0[2][2] = 3000.0;
    {
        int row;
        int col;
        for (row = 0; row < 3; ++row) {
            for (col = 0; col < 3; ++col) {
                d1[row][col] = 2.0 * d0[row][col];
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        int j;
        for (j = 0; j < 3; ++j) {
            dm[i][j] = d0[i][j] + 0.5 * (d1[i][j] - d0[i][j]);
        }
    }
    for (i = 0; i < 3; ++i) {
        expected[i] = -(dm[i][0] * eps[0] + dm[i][1] * eps[1] +
                        dm[i][2] * eps[2]);
    }
    expected[3] = expected[4] = expected[5] = 0.0;
    max_stress = 0.0;
    for (i = 0; i < result.element_ip_count[0]; ++i) {
        int c;
        for (c = 0; c < 6; ++c) {
            double diff = fabs(result.element_stress[i * 6 + c] -
                               expected[c]);
            if (diff > max_stress) {
                max_stress = diff;
            }
        }
    }
    SOLID_CHECK(max_stress < 1.0e-8,
                "温度相关正交弹性+ORTHO 膨胀约束热应力解析错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* DAT/FRD 输出数值检查：全固定 ORTHO 膨胀，测点应力解析已知。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
             "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*BOUNDARY\nNALL,1,3\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=EALL\nS,E\n"
             "*NODE FILE\nU\n*EL FILE\nS,E\n*END STEP\n",
             output_mat);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso3d_output.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/aniso3d_output", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    {
        double lambda = 1000.0 * 0.3 /
                        ((1.0 + 0.3) * (1.0 - 2.0 * 0.3));
        double shear = 1000.0 / (2.0 * (1.0 + 0.3));
        expected[0] = -((lambda + 2.0 * shear) * 1e-5 + lambda * 2e-5 +
                        lambda * 3e-5) *
                      100.0;
        expected[1] = -(lambda * 1e-5 + (lambda + 2.0 * shear) * 2e-5 +
                        lambda * 3e-5) *
                      100.0;
        expected[2] = -(lambda * 1e-5 + lambda * 2e-5 +
                        (lambda + 2.0 * shear) * 3e-5) *
                      100.0;
        expected[3] = expected[4] = expected[5] = 0.0;
    }
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    SOLID_CHECK(read_dat_first_stress(dat_path, dat_stress) == 1,
                "DAT 文件应包含应力块数据行");
    if (read_dat_first_stress(dat_path, dat_stress) == 1) {
        double max_diff = 0.0;
        for (i = 0; i < 6; ++i) {
            double diff = fabs(dat_stress[i] - expected[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
        }
        SOLID_CHECK(max_diff < 1.0e-5,
                    "DAT 应力块数值应与约束热应力解析值一致");
    }
    SOLID_CHECK(read_frd_value(frd_path, "STRESS", 1, 0, &frd_value) == 1 &&
                    fabs(frd_value - expected[0]) < 1.0e-5,
                "FRD 节点平均应力分量应与约束热应力解析值一致");
    SOLID_CHECK(read_frd_value(frd_path, "TOSTRAIN", 1, 0, &frd_value) == 1 &&
                    fabs(frd_value) < 1.0e-5,
                "FRD 固定节点平均总应变分量应接近零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
