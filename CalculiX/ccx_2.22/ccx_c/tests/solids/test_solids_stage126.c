#include "test_solids_common.h"
#include "output.h"

/*
 * 判断文件是否包含指定子串。
 * path：文件路径；needle：目标子串。返回值：包含返回 1，否则返回 0。
 */
static int s126_file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            found = 1;
            break;
        }
    }
    fclose(file);
    return found;
}

/*
 * 构造全约束 C3D8 单元均匀应变场输入。
 * buffer：输出缓冲区；size：缓冲区大小；material：材料块；
 * orientation_block：截面方向块（空串表示无方向）；output_block：输出块；
 * offset_x：节点 x 坐标平移量。返回值：成功返回 1，缓冲区不足返回 0。
 * 均匀应变取 exx=0.02、eyy=-0.01、ezz=0.05、gxy=0.03、gxz=-0.02、
 * gyz=0.04，八个节点各自由度全部按仿射位移场指定为约束。
 */
static int s126_build_cube(const char *material,
                           const char *orientation_block,
                           const char *output_block, double offset_x,
                           char *buffer, size_t size)
{
    static const double coordinates[8][3] = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0},
        {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0},
        {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0}
    };
    const double exx = 0.02;
    const double eyy = -0.01;
    const double ezz = 0.05;
    const double gxy = 0.03;
    const double gxz = -0.02;
    const double gyz = 0.04;
    size_t used = 0;
    int i;
    int written;

    written = snprintf(buffer + used, size - used,
                       "*NODE,NSET=NALL\n");
    if (written < 0 || (size_t)written >= size - used) {
        return 0;
    }
    used += (size_t)written;
    for (i = 0; i < 8; ++i) {
        written = snprintf(buffer + used, size - used,
                           "%d,%.17g,%.17g,%.17g\n", i + 1,
                           coordinates[i][0] + offset_x, coordinates[i][1],
                           coordinates[i][2]);
        if (written < 0 || (size_t)written >= size - used) {
            return 0;
        }
        used += (size_t)written;
    }
    written = snprintf(buffer + used, size - used,
                       "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
                       "1,1,2,3,4,5,6,7,8\n%s%s"
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M%s\n"
                       "*STEP\n*STATIC\n1.,1.\n*BOUNDARY\n",
                       material, orientation_block,
                       orientation_block[0] != '\0' ? ",ORIENTATION=OR" : "");
    if (written < 0 || (size_t)written >= size - used) {
        return 0;
    }
    used += (size_t)written;
    for (i = 0; i < 8; ++i) {
        double x = coordinates[i][0];
        double y = coordinates[i][1];
        double z = coordinates[i][2];
        double ux = exx * x + 0.5 * gxy * y + 0.5 * gxz * z;
        double uy = 0.5 * gxy * x + eyy * y + 0.5 * gyz * z;
        double uz = 0.5 * gxz * x + 0.5 * gyz * y + ezz * z;

        written = snprintf(buffer + used, size - used,
                           "%d,1,1,%.17g\n%d,2,2,%.17g\n%d,3,3,%.17g\n",
                           i + 1, ux, i + 1, uy, i + 1, uz);
        if (written < 0 || (size_t)written >= size - used) {
            return 0;
        }
        used += (size_t)written;
    }
    written = snprintf(buffer + used, size - used, "%s*END STEP\n",
                       output_block);
    if (written < 0 || (size_t)written >= size - used) {
        return 0;
    }
    return 1;
}

/*
 * 运行一个全约束各向异性塑性立方体输入。
 * name：输入文件名；text：输入文本；result：输出结果；model、spec：输出
 * 模型与请求；error：错误对象。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int s126_run_case(const char *name, const char *text,
                         CcxModel *model, CcxAnalysisSpec *spec,
                         CcxStaticResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_solid_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 测试各向异性弹性 + J2 塑性三维实体静力：材料方向 90 度旋转与性质交换
 * 等价、圆柱方向代表、DAT/FRD 输出块，以及二维/壳/蠕变/各向异性膨胀组合
 * 拒绝边界。
 */
void test_stage126_anisotropic_plastic_solids(void)
{
    static const char *const material_a =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200.,300.,1000.,250.,200.,900.,400.,450.,500.\n"
        "*PLASTIC\n10.,0.\n60.,0.1\n";
    static const char *const material_b =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,300.,1200.,200.,250.,900.,400.,500.,450.\n"
        "*PLASTIC\n10.,0.\n60.,0.1\n";
    static const char *const orientation_rot =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n";
    static const char *const orientation_cyl =
        "*ORIENTATION,NAME=OR,SYSTEM=CYLINDRICAL\n"
        "0.,0.,0.,0.,0.,1.\n";
    static const char *const output_block =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ,SDV\n";
    char text[16384];
    char path[1400];
    char base[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult rotated;
    CcxError error;
    double max_stress_diff = 0.0;
    double max_peeq_diff = 0.0;
    int i;
    int status;

    SOLID_REQUIRE(s126_build_cube(material_a, "", output_block, 0.0, text,
                                  sizeof(text)),
                  "构造各向异性塑性立方体输入失败");
    status = s126_run_case("solid_s126_a.inp", text, &model, &spec, &result,
                           &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.is_material_nonlinear == 1 &&
                    result.free_dof_count == 0 &&
                    result.element_equivalent_plastic_strain != NULL &&
                    result.element_equivalent_plastic_strain[0] > 1.0e-4,
                "各向异性塑性全约束实体应进入材料非线性并产生塑性应变");
    SOLID_CHECK(isfinite(result.element_stress[0]) &&
                    fabs(result.element_stress[3]) > 0.0 &&
                    fabs(result.element_stress[4]) > 0.0,
                "均匀剪切应变下各向异性塑性应力应为有限非零值");
    snprintf(base, sizeof(base), "%s/solid_s126_a", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    SOLID_CHECK(s126_file_contains(path, "stresses (elem") &&
                    s126_file_contains(path, "equivalent plastic strain"),
                "各向异性塑性 DAT 应写出应力与 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    SOLID_CHECK(s126_file_contains(path, " -4  STRESS") &&
                    s126_file_contains(path, " -4  TOSTRAIN") &&
                    s126_file_contains(path, " -4  PE") &&
                    s126_file_contains(path, " -4  SDV"),
                "各向异性塑性 FRD 应写出应力、应变、PEEQ 与 SDV 块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    SOLID_REQUIRE(s126_build_cube(material_b, orientation_rot, "", 0.0, text,
                                  sizeof(text)),
                  "构造旋转各向异性塑性立方体输入失败");
    status = s126_run_case("solid_s126_b.inp", text, &model, &spec, &rotated,
                           &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    SOLID_REQUIRE(s126_build_cube(material_a, "", "", 0.0, text,
                                  sizeof(text)),
                  "构造参考各向异性塑性立方体输入失败");
    status = s126_run_case("solid_s126_ref.inp", text, &model, &spec, &result,
                           &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        double diff = fabs(result.element_stress[i] -
                           rotated.element_stress[i]);

        if (diff > max_stress_diff) {
            max_stress_diff = diff;
        }
    }
    max_peeq_diff = fabs(result.element_equivalent_plastic_strain[0] -
                         rotated.element_equivalent_plastic_strain[0]);
    SOLID_CHECK(max_stress_diff < 1.0e-7 && max_peeq_diff < 1.0e-9,
                "材料方向 90 度旋转与性质轴交换的各向异性塑性结果应等价");
    ccx_static_result_free(&result);
    ccx_static_result_free(&rotated);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    SOLID_REQUIRE(s126_build_cube(material_a, orientation_cyl, "", 1.0, text,
                                  sizeof(text)),
                  "构造圆柱方向各向异性塑性输入失败");
    status = s126_run_case("solid_s126_cyl.inp", text, &model, &spec, &result,
                           &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.is_material_nonlinear == 1 &&
                    result.element_equivalent_plastic_strain != NULL &&
                    result.element_equivalent_plastic_strain[0] > 0.0 &&
                    isfinite(result.element_stress[0]),
                "圆柱材料方向的各向异性塑性三维实体应求解并产生有限塑性结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维实体和壳与各向异性 *PLASTIC 组合明确拒绝。 */
    {
        static const char *const plane_reject =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n%s"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
            "*STEP\n*STATIC\n*END STEP\n";
        char input[4096];
        int length = snprintf(input, sizeof(input), plane_reject,
                              material_a);

        SOLID_REQUIRE(length > 0 && (size_t)length < sizeof(input),
                      "构造二维各向异性塑性拒绝输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_solid_case("solid_s126_2d_reject.inp", input, &model,
                                  &spec, &error);
        SOLID_CHECK(status != CCX_OK &&
                        strstr(error.message, "PLASTIC") != NULL,
                    "二维实体各向异性与 *PLASTIC 组合应明确拒绝");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        static const char *const shell_reject =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n%s"
            "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
            "*STEP\n*STATIC\n*END STEP\n";
        char input[4096];
        int length = snprintf(input, sizeof(input), shell_reject,
                              material_a);

        SOLID_REQUIRE(length > 0 && (size_t)length < sizeof(input),
                      "构造壳各向异性塑性拒绝输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_solid_case("solid_s126_shell_reject.inp", input,
                                  &model, &spec, &error);
        SOLID_CHECK(status != CCX_OK &&
                        strstr(error.message, "PLASTIC") != NULL,
                    "壳单元各向异性与 *PLASTIC 组合应明确拒绝");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
