#include "test_solids_common.h"
#include "output.h"

static int read_dat_first_stress_pair(const char *path, const double *sxx,
                                      const double *syy, const double *ezz);
static int read_frd_first_strain_ezz(const char *path, const double *ezz);

/*
 * 二维实体各向异性热膨胀测试：全部 16 种平面应变、平面应力和轴对称
 * 完全/减缩积分实体的自由膨胀、约束热应力/反力/应变输出、平面应力 εzz
 * 热应变修正、ANISO 面内剪热膨胀、温度相关材料、ZERO、厚度和 DAT/FRD
 * 数值检查。
 */

static const CcxElementType expansion_2d_types[16] = {
    CCX_ELEMENT_CPE3, CCX_ELEMENT_CPE4, CCX_ELEMENT_CPE4R,
    CCX_ELEMENT_CPE6, CCX_ELEMENT_CPE8, CCX_ELEMENT_CPS3,
    CCX_ELEMENT_CPS4, CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPS6,
    CCX_ELEMENT_CPS8, CCX_ELEMENT_CAX3, CCX_ELEMENT_CAX4,
    CCX_ELEMENT_CAX4R, CCX_ELEMENT_CAX6, CCX_ELEMENT_CAX8,
    CCX_ELEMENT_CAX8R
};

/*
 * 构造指定二维实体类型的网格、单元和节点集文本。
 * type：二维实体类型；buffer、size：输出缓冲区及容量。
 * 平面单元为单位正方形，轴对称单元半径 1 到 2、轴向 0 到 1。
 * 返回值：成功返回 1，失败返回 0。
 */
static int build_2d_expansion_mesh(CcxElementType type, char *buffer,
                                   size_t size)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(type);
    const char *nodes;
    const char *elements;
    const char *sets;
    int axisym;
    int length;

    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 2) {
        return 0;
    }
    axisym = ccx_element_type_is_axisymmetric(type);
    if (info->family == CCX_SHAPE_TRI3 ||
        info->family == CCX_SHAPE_QUAD4) {
        nodes = axisym ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                       : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n";
        elements = (info->family == CCX_SHAPE_TRI3)
                       ? "1,1,2,3\n2,1,3,4\n"
                       : "1,1,2,3,4\n";
        sets = axisym ? "*NSET,NSET=BOT\n1,2\n*NSET,NSET=TOP\n3,4\n"
                      : "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
                        "*NSET,NSET=RIGHT\n2,3\n";
    } else if (info->family == CCX_SHAPE_TRI6 ||
               info->family == CCX_SHAPE_QUAD8) {
        if (info->family == CCX_SHAPE_TRI6) {
            nodes = axisym
                        ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                          "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n9,1.5,0.5\n"
                        : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                          "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n9,0.5,0.5\n";
            elements = "1,1,2,3,5,6,9\n2,1,3,4,9,7,8\n";
        } else {
            nodes = axisym
                        ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                          "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n"
                        : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                          "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n";
            elements = "1,1,2,3,4,5,6,7,8\n";
        }
        sets = axisym ? "*NSET,NSET=BOT\n1,2,5\n*NSET,NSET=TOP\n3,4,7\n"
                      : "*NSET,NSET=LEFT\n1,4,8\n*NSET,NSET=BOT\n1,2,5\n"
                        "*NSET,NSET=RIGHT\n2,3,6\n";
    } else {
        return 0;
    }
    length = snprintf(buffer, size,
                      "*NODE,NSET=NALL\n%s"
                      "*ELEMENT,TYPE=%s,ELSET=EALL\n%s%s",
                      nodes, info->name, elements, sets);
    return length > 0 && (size_t)length < size;
}

/*
 * 构造指定二维实体类型的热膨胀静力输入文本。
 * type：类型；material_block：材料文本；fixed_all：1 表示全部自由度固定；
 * strain：自由膨胀用 3x3 应变张量（行主序），固定时为 NULL；thickness：截面
 * 厚度；output：1 添加节点/单元 DAT 和 FRD 输出；buffer、size：输出缓冲。
 * 返回值：成功返回 1，失败返回 0。
 */
static int build_2d_expansion_input(CcxElementType type,
                                    const char *material_block, int fixed_all,
                                    const double *strain, double thickness,
                                    int output, char *buffer, size_t size)
{
    char mesh[4096];
    char boundary[512];
    const char *output_text = output
                                  ? "*NODE PRINT,NSET=NALL\nU,RF\n"
                                    "*EL PRINT,ELSET=EALL\nS,E\n"
                                    "*NODE FILE\nU\n*EL FILE\nS,E\n"
                                  : "";
    int axisym = ccx_element_type_is_axisymmetric(type);
    int length;

    if (!build_2d_expansion_mesh(type, mesh, sizeof(mesh))) {
        return 0;
    }
    if (fixed_all) {
        snprintf(boundary, sizeof(boundary), "*BOUNDARY\nNALL,1,2\n");
    } else if (axisym) {
        snprintf(boundary, sizeof(boundary), "*BOUNDARY\nBOT,2,2\n");
    } else {
        double node2_y = (strain != NULL) ? strain[3] : 0.0;
        snprintf(boundary, sizeof(boundary),
                 "*BOUNDARY\n1,1,2\n2,2,2,%.17g\n", node2_y);
    }
    length = snprintf(
        buffer, size,
        "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n%.17g\n%s"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n%s*END STEP\n",
        mesh, material_block, thickness, boundary, output_text);
    return length > 0 && (size_t)length < size;
}

/*
 * 检查给定二维实体类型的自由热膨胀位移、应力/εzz 解析和残差。
 */
static void check_2d_free_type(CcxElementType type, const char *tag)
{
    static const char *const ortho_mat =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    static const char *const aniso_mat =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ANISO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,4e-6,0.,0.\n";
    static const char *const axisym_mat =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,1e-5\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int axisym = ccx_element_type_is_axisymmetric(type);
    int plane_strain = solid_test_is_plane_strain(type);
    int mode;
    int mode_count = axisym ? 1 : 2;
    int status;

    for (mode = 0; mode < mode_count; ++mode) {
        double strain[3][3] = {{0}};
        double alpha[6] = {0};
        double dt = 100.0;
        double expected_stress[6];
        double max_disp = 0.0;
        double max_stress = 0.0;
        int i;
        int c;

        if (axisym) {
            alpha[0] = 1e-5; alpha[1] = 2e-5; alpha[2] = 1e-5;
            alpha[3] = 0.0;
        } else if (mode == 0) {
            alpha[0] = 1e-5; alpha[1] = 2e-5; alpha[2] = 3e-5;
            alpha[3] = 0.0;
        } else {
            alpha[0] = 1e-5; alpha[1] = 2e-5; alpha[2] = 3e-5;
            alpha[3] = 4e-6;
        }
        strain[0][0] = alpha[0] * dt;
        strain[1][1] = alpha[1] * dt;
        strain[2][2] = alpha[2] * dt;
        strain[0][1] = strain[1][0] = 0.5 * alpha[3] * dt;
        SOLID_REQUIRE(build_2d_expansion_input(
                          type,
                          axisym ? axisym_mat
                                 : (mode == 0 ? ortho_mat : aniso_mat),
                          0, &strain[0][0], 1.0, 0, text, sizeof(text)),
                      "构造二维自由膨胀输入失败");
        snprintf(name, sizeof(name), "aniso2d_free_%s_%d.inp", tag, mode);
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
            double ux;
            double uy;
            if (axisym) {
                ux = alpha[0] * dt * x;
                uy = alpha[1] * dt * y;
            } else if (plane_strain) {
                /* 平面应变面外约束引起泊松面内机械应变 ν αzz ΔT。 */
                double exx = strain[0][0] + 0.3 * alpha[2] * dt;
                double eyy = strain[1][1] + 0.3 * alpha[2] * dt;
                ux = exx * x + strain[0][1] * y;
                uy = strain[1][0] * x + eyy * y;
            } else {
                ux = strain[0][0] * x + strain[0][1] * y;
                uy = strain[1][0] * x + strain[1][1] * y;
            }
            {
                double d = fmax(fabs(result.displacements[i * 3] - ux),
                                fabs(result.displacements[i * 3 + 1] - uy));
                if (d > max_disp) {
                    max_disp = d;
                }
            }
        }
        if (axisym) {
            expected_stress[0] = expected_stress[1] = expected_stress[2] = 0.0;
            expected_stress[3] = expected_stress[4] = expected_stress[5] = 0.0;
        } else if (plane_strain) {
            expected_stress[0] = 0.0;
            expected_stress[1] = 0.0;
            expected_stress[2] = -1000.0 * alpha[2] * dt;
            expected_stress[3] = expected_stress[4] = expected_stress[5] = 0.0;
        } else {
            expected_stress[0] = expected_stress[1] = expected_stress[2] = 0.0;
            expected_stress[3] = expected_stress[4] = expected_stress[5] = 0.0;
        }
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected_stress[c]);
                if (diff > max_stress) {
                    max_stress = diff;
                }
            }
        }
        SOLID_CHECK(max_disp < 1.0e-11,
                    axisym ? "轴对称 ORTHO 自由热膨胀位移错误"
                           : "二维各向同性弹性自由热膨胀位移错误");
        SOLID_CHECK(max_stress < 1.0e-6,
                    axisym ? "轴对称自由热膨胀应力应接近零"
                           : "二维自由热膨胀应力应等于解析值");
        if (!axisym && !plane_strain) {
            double ezz_err = 0.0;
            for (i = 0; i < result.element_ip_count[0]; ++i) {
                double diff = fabs(result.element_strain[i * 6 + 2] -
                                   alpha[2] * dt);
                if (diff > ezz_err) {
                    ezz_err = diff;
                }
            }
            SOLID_CHECK(ezz_err < 1.0e-10,
                        "平面应力自由膨胀输出 εzz 应等于热应变");
        }
        SOLID_CHECK(result.max_free_residual < 1.0e-8,
                    "二维自由热膨胀残差过大");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查全部 16 种二维实体的自由热膨胀。
 */
void test_2d_anisotropic_free_expansion_types(void)
{
    int i;

    for (i = 0; i < 16; ++i) {
        check_2d_free_type(expansion_2d_types[i],
                           ccx_element_type_info(expansion_2d_types[i])->name);
    }
}

/*
 * 检查全部 16 种二维实体的全固定约束热应力解析、平面应力 εzz 修正和
 * 二维 ANISO 面内剪热膨胀。
 */
void test_2d_anisotropic_constrained_stress(void)
{
    static const char *const ortho_mat =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    static const char *const aniso_mat =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ANISO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,4e-6,0.,0.\n";
    double lambda = 1000.0 * 0.3 /
                    ((1.0 + 0.3) * (1.0 - 2.0 * 0.3));
    double shear = 1000.0 / (2.0 * (1.0 + 0.3));
    double nu = 0.3;
    double E = 1000.0;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int t;
    int i;
    int c;
    int status;

    for (t = 0; t < 16; ++t) {
        CcxElementType type = expansion_2d_types[t];
        int axisym = ccx_element_type_is_axisymmetric(type);
        int plane_strain = solid_test_is_plane_strain(type);
        double alpha[3] = {1e-5, 2e-5, 3e-5};
        double dt = 100.0;
        double expected[6];
        double expected_ezz = 0.0;
        double max_err = 0.0;

        if (axisym) {
            expected[0] = -((lambda + 2.0 * shear) * alpha[0] +
                            lambda * alpha[1] + lambda * alpha[2]) * dt;
            expected[1] = -(lambda * alpha[0] +
                            (lambda + 2.0 * shear) * alpha[1] +
                            lambda * alpha[2]) * dt;
            expected[2] = -(lambda * alpha[0] + lambda * alpha[1] +
                            (lambda + 2.0 * shear) * alpha[2]) * dt;
            expected[3] = expected[4] = expected[5] = 0.0;
        } else if (plane_strain) {
            expected[0] = -((lambda + 2.0 * shear) * alpha[0] +
                            lambda * alpha[1] + lambda * alpha[2]) * dt;
            expected[1] = -(lambda * alpha[0] +
                            (lambda + 2.0 * shear) * alpha[1] +
                            lambda * alpha[2]) * dt;
            expected[2] = -(lambda * alpha[0] + lambda * alpha[1] +
                            (lambda + 2.0 * shear) * alpha[2]) * dt;
            expected[3] = expected[4] = expected[5] = 0.0;
        } else {
            expected[0] = -E / (1.0 - nu * nu) *
                          (alpha[0] + nu * alpha[1]) * dt;
            expected[1] = -E / (1.0 - nu * nu) *
                          (alpha[1] + nu * alpha[0]) * dt;
            expected[2] = 0.0;
            expected[3] = expected[4] = expected[5] = 0.0;
            expected_ezz = alpha[2] * dt +
                           nu / (1.0 - nu) *
                               (alpha[0] + alpha[1]) * dt;
        }
        SOLID_REQUIRE(build_2d_expansion_input(
                          type, ortho_mat, 1, NULL, 1.0, 0, text,
                          sizeof(text)),
                      "构造二维约束热应力输入失败");
        snprintf(name, sizeof(name), "aniso2d_constrained_%s.inp",
                 ccx_element_type_info(type)->name);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case(name, text, &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected[c]);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
            if (!axisym && !plane_strain) {
                double diff = fabs(result.element_strain[i * 6 + 2] -
                                   expected_ezz);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
        }
        SOLID_CHECK(max_err < 1.0e-8,
                    axisym ? "轴对称约束热应力解析错误"
                           : "二维约束热应力/εzz 解析错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 平面应力 ANISO 面内剪固定约束：σxy = -G*αxy*ΔT。 */
    {
        double expected[6];
        double max_err = 0.0;

        expected[0] = -E / (1.0 - nu * nu) *
                      (1e-5 + nu * 2e-5) * 100.0;
        expected[1] = -E / (1.0 - nu * nu) *
                      (2e-5 + nu * 1e-5) * 100.0;
        expected[2] = 0.0;
        expected[3] = -shear * 4e-6 * 100.0;
        expected[4] = expected[5] = 0.0;
        SOLID_REQUIRE(build_2d_expansion_input(
                          CCX_ELEMENT_CPS4, aniso_mat, 1, NULL, 1.0, 0,
                          text, sizeof(text)),
                      "构造 CPS4 ANISO 约束输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso2d_cps4_shear_constrained.inp",
                                  text, &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected[c]);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
        }
        SOLID_CHECK(max_err < 1.0e-8,
                    "CPS4 ANISO 面内剪约束热应力解析错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 轴对称 CAX4 ANISO 含面内剪 αxy（γr-z）固定约束解析应力。 */
    {
        double expected[6];
        double max_err = 0.0;

        expected[0] = -((lambda + 2.0 * shear) * 1e-5 +
                        lambda * 2e-5 + lambda * 3e-5) * 100.0;
        expected[1] = -(lambda * 1e-5 + (lambda + 2.0 * shear) * 2e-5 +
                        lambda * 3e-5) * 100.0;
        expected[2] = -(lambda * 1e-5 + lambda * 2e-5 +
                        (lambda + 2.0 * shear) * 3e-5) * 100.0;
        expected[3] = -shear * 4e-6 * 100.0;
        expected[4] = expected[5] = 0.0;
        SOLID_REQUIRE(build_2d_expansion_input(
                          CCX_ELEMENT_CAX4, aniso_mat, 1, NULL, 1.0, 0,
                          text, sizeof(text)),
                      "构造 CAX4 ANISO 约束输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso2d_cax4_shear_constrained.inp",
                                  text, &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected[c]);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
        }
        SOLID_CHECK(max_err < 1.0e-8,
                    "CAX4 ANISO 环向/面内剪约束热应力解析错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 平面应变 CPE4 厚度 2.5：约束反力应随厚度缩放且自由膨胀位移不变。 */
    {
        double thickness = 2.5;
        double sigma_xx = -((lambda + 2.0 * shear) * 1e-5 +
                            lambda * 2e-5 + lambda * 3e-5) * 100.0;
        double reaction_sum = 0.0;
        SOLID_REQUIRE(build_2d_expansion_input(
                          CCX_ELEMENT_CPE4, ortho_mat, 1, NULL, thickness,
                          0, text, sizeof(text)),
                      "构造 CPE4 厚度约束输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso2d_cpe4_thickness.inp", text,
                                  &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < model.node_count; ++i) {
            if (fabs(model.nodes[i].xyz[0] - 1.0) < 1.0e-12) {
                reaction_sum += result.reactions[i * 3];
            }
        }
        SOLID_CHECK(fabs(reaction_sum - sigma_xx * thickness) < 1.0e-7,
                    "CPE4 约束反力应等于应力乘以高度和厚度");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        SOLID_REQUIRE(build_2d_expansion_input(
                          CCX_ELEMENT_CPS4, ortho_mat, 1, NULL, thickness,
                          0, text, sizeof(text)),
                      "构造 CPS4 厚度约束输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso2d_cps4_thickness.inp", text,
                                  &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        reaction_sum = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            if (fabs(model.nodes[i].xyz[0] - 1.0) < 1.0e-12) {
                reaction_sum += result.reactions[i * 3];
            }
        }
        SOLID_CHECK(fabs(reaction_sum -
                         (-E / (1.0 - nu * nu) * (1e-5 + nu * 2e-5) *
                          100.0) * thickness) < 1.0e-7,
                    "CPS4 约束反力应等于应力乘以高度和厚度");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 二维 ANISO 面外剪非零在单元热载荷入口明确报错。 */
    {
        CcxModel expansion_model;
        CcxSolidGeometry geometry;
        double coefficients[6] = {1e-5, 2e-5, 3e-5, 0.0, 1e-6, 0.0};
        double temperature[4] = {100.0, 100.0, 100.0, 100.0};
        double load[16];

        ccx_error_init(&error);
        ccx_model_init(&expansion_model);
        SOLID_REQUIRE(ccx_model_add_material(&expansion_model, "M", &error) ==
                          CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_set_elastic(&expansion_model, 0, 1000.0,
                                            0.3, &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_set_expansion_vector(
                          &expansion_model, 0,
                          CCX_EXPANSION_ANISOTROPIC, coefficients, 0.0,
                          &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_CPE4, 1.0,
                                           &geometry) == CCX_OK,
                      "构造 CPE4 几何失败");
        status = ccx_solid_thermal_load(&geometry,
                                        &expansion_model.materials[0],
                                        temperature, load, &error);
        SOLID_CHECK(status != CCX_OK &&
                        strstr(error.message, "二维实体") != NULL,
                    "二维 ANISO αxz 非零热载荷应明确报错");
        ccx_model_free(&expansion_model);
    }
}

/*
 * 检查二维温度相关 ORTHO 膨胀与温度相关正交弹性矩阵、ZERO、
 * 平面应力 εzz 和 DAT/FRD 输出数值。
 */
void test_2d_anisotropic_temperature_and_output(void)
{
    static const char *const temp_mat =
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
    double ezz_expected;
    double eps[3];
    double max_disp;
    double max_err;
    int i;
    int status;

    /* CPS4 自由温度相关 ORTHO 膨胀：T 20->50，检查位移与 εzz secant。 */
    {
        static const char *const prefix_mesh =
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
            "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
            "*NSET,NSET=RIGHT\n2,3\n";
        char input[8192];
        eps[0] = 1.5e-5 * 50.0 - 1.2e-5 * 20.0;
        eps[1] = 3.0e-5 * 50.0 - 2.4e-5 * 20.0;
        eps[2] = 4.5e-5 * 50.0 - 3.6e-5 * 20.0;
        snprintf(input, sizeof(input),
                 "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
                 "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
                 "*BOUNDARY\n1,1,2\n2,2,2,0.\n"
                 "*STEP\n*STATIC\n*TEMPERATURE\nNALL,50.\n*END STEP\n",
                 prefix_mesh, temp_mat);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso2d_temp_free.inp", input, &model,
                                  &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_disp = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            double d = fmax(fabs(result.displacements[i * 3] -
                                 eps[0] * model.nodes[i].xyz[0]),
                            fabs(result.displacements[i * 3 + 1] -
                                 eps[1] * model.nodes[i].xyz[1]));
            if (d > max_disp) {
                max_disp = d;
            }
        }
        SOLID_CHECK(max_disp < 1.0e-11,
                    "二维温度相关 ORTHO 自由膨胀位移错误");
        max_err = 0.0;
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            double diff = fabs(result.element_strain[i * 6 + 2] - eps[2]);
            if (diff > max_err) {
                max_err = diff;
            }
        }
        SOLID_CHECK(max_err < 1.0e-10,
                    "二维平面应力温度相关 εzz 应等于 secant 热应变");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 全固定温度相关正交弹性 + ORTHO 膨胀解析应力。 */
    {
        static const char *const prefix =
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
            "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
            "*NSET,NSET=RIGHT\n2,3\n";
        double expected[6];
        eps[0] = 1.5e-5 * 50.0 - 1.2e-5 * 20.0;
        eps[1] = 3.0e-5 * 50.0 - 2.4e-5 * 20.0;
        eps[2] = 4.5e-5 * 50.0 - 3.6e-5 * 20.0;
        /* 平面应力缩聚：以 full 矩阵面内 2x2 缩聚公式计算精确值。 */
        {
            double d11 = 1.5 * 1000.0;
            double d12 = 1.5 * 300.0;
            double d13 = 1.5 * 200.0;
            double d22 = 1.5 * 2000.0;
            double d23 = 1.5 * 250.0;
            double d33 = 1.5 * 3000.0;
            double c11 = d11 - d13 * d13 / d33;
            double c12 = d12 - d13 * d23 / d33;
            double c22 = d22 - d23 * d23 / d33;
            expected[0] = -(c11 * eps[0] + c12 * eps[1]);
            expected[1] = -(c12 * eps[0] + c22 * eps[1]);
            expected[2] = 0.0;
            expected[3] = expected[4] = expected[5] = 0.0;
            ezz_expected = eps[2] + (200.0 * eps[0] + 250.0 * eps[1]) /
                                       3000.0;
        }
        snprintf(text, sizeof(text),
                 "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
                 "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
                 "*BOUNDARY\nNALL,1,2\n"
                 "*STEP\n*STATIC\n*TEMPERATURE\nNALL,50.\n*END STEP\n",
                 prefix, temp_ortho_elastic);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso2d_temp_constrained.inp", text,
                                  &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_err = 0.0;
        for (i = 0; i < result.element_ip_count[0]; ++i) {
            int c;
            for (c = 0; c < 6; ++c) {
                double diff = fabs(result.element_stress[i * 6 + c] -
                                   expected[c]);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
            {
                double diff = fabs(result.element_strain[i * 6 + 2] -
                                   ezz_expected);
                if (diff > max_err) {
                    max_err = diff;
                }
            }
        }
        SOLID_CHECK(max_err < 1.0e-8,
                    "二维温度相关正交弹性+ORTHO 膨胀约束应力/εzz 解析错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* CPS4 输出 DAT/FRD 应力应变数值（εzz 包含热应变）。 */
    {
        char input[8192];
        double sigma_xx = -1000.0 / (1.0 - 0.09) * (1e-5 + 0.3 * 2e-5) *
                          100.0;
        double sigma_yy = -1000.0 / (1.0 - 0.09) * (2e-5 + 0.3 * 1e-5) *
                          100.0;
        double ezz = 3e-5 * 100.0 + 0.3 / 0.7 * (1e-5 + 2e-5) * 100.0;
        SOLID_REQUIRE(build_2d_expansion_input(
                          CCX_ELEMENT_CPS4, output_mat, 1, NULL, 1.0, 1,
                          input, sizeof(input)),
                      "构造 CPS4 输出输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("aniso2d_output.inp", input, &model,
                                  &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        snprintf(base, sizeof(base), "%s/aniso2d_output", g_solid_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        SOLID_CHECK(read_dat_first_stress_pair(dat_path, &sigma_xx,
                                               &sigma_yy, &ezz),
                    "DAT 文件应包含 CPS4 应力块且数值解析一致");
        SOLID_CHECK(read_frd_first_strain_ezz(frd_path, &ezz),
                    "FRD TOSTRAIN 的 EZZ 应包含热应变");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 读取 .dat 首个应力行并检查 σxx、σyy 与给定值一致。
 * path：DAT 路径；sxx、syy：输入期望值；ezz：输入期望 εzz。返回值：匹配 1。
 */
static int read_dat_first_stress_pair(const char *path, const double *sxx,
                                      const double *syy, const double *ezz)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_stress = 0;
    int in_strain = 0;
    int stress_ok = 0;
    int strain_ok = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "stresses (elem") != NULL) {
            in_stress = 1;
            in_strain = 0;
            continue;
        }
        if (strstr(line, "strains (elem") != NULL) {
            in_strain = 1;
            in_stress = 0;
            continue;
        }
        if (in_stress) {
            long long id;
            int ip;
            double v[6];
            if (sscanf(line, "%lld %d %lf %lf %lf %lf %lf %lf", &id, &ip,
                       &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 8) {
                stress_ok = fabs(v[0] - *sxx) < 1.0e-4 &&
                            fabs(v[1] - *syy) < 1.0e-4 &&
                            fabs(v[2]) < 1.0e-5;
                in_stress = 0;
            }
        } else if (in_strain) {
            long long id;
            int ip;
            double v[6];
            if (sscanf(line, "%lld %d %lf %lf %lf %lf %lf %lf", &id, &ip,
                       &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 8) {
                strain_ok = fabs(v[2] - *ezz) < 1.0e-4;
                in_strain = 0;
            }
        }
    }
    fclose(file);
    return stress_ok && strain_ok;
}

/*
 * 读取 FRD TOSTRAIN 块首节点第三分量 EZZ 并与期望值比较。
 * path：FRD 路径；ezz：输入期望值。返回值：匹配返回 1。
 */
static int read_frd_first_strain_ezz(const char *path, const double *ezz)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int ok = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];
            if (sscanf(line + 3, "%31s", name) == 1 &&
                strcmp(name, "TOSTRAIN") == 0) {
                in_block = 1;
            } else {
                in_block = 0;
            }
            continue;
        }
        if (in_block && strncmp(line, " -1", 3) == 0) {
            double ezz_value = 0.0;
            char field[16];
            memcpy(field, line + 13 + 12 * 2, 12);
            field[12] = '\0';
            ezz_value = strtod(field, NULL);
            ok = fabs(ezz_value - *ezz) < 1.0e-4;
            break;
        }
    }
    fclose(file);
    return ok;
}
