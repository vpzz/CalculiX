#include "test_solids_common.h"
#include "output.h"

/*
 * 统计 .dat 文件中以 " L" 结尾的局部坐标结果行数。
 * path：dat 文件路径。
 * 返回值：局部结果行数量，文件无法打开返回 -1。
 */
static int stage123_count_local_rows(const char *path)
{
    FILE *file = fopen(path, "r");
    char line[512];
    int count = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        size_t length = strlen(line);

        while (length > 0 &&
               (line[length - 1] == '\n' || line[length - 1] == '\r')) {
            line[--length] = '\0';
        }
        if (length >= 2 && line[length - 2] == ' ' &&
            line[length - 1] == 'L') {
            ++count;
        }
    }
    fclose(file);
    return count;
}

/*
 * 对 C3D8 立方体运行带节点局部变换的模型和等效整体载荷模型并比较。
 * name：测试算例名；transform_block：*TRANSFORM 定义文本；
 * with_frequency：1 表示第一步静力预载后追加 *FREQUENCY 步比较特征值，
 * 0 表示仅比较静力位移、反力与局部输出标记。
 */
static void stage123_cube_pair(const char *name, const char *transform_block,
                               int with_frequency)
{
    static const char *const mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*NSET,NSET=XFIX\n1,4,5,8\n*NSET,NSET=XLOAD\n2,3,6,7\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";
    static const int loaded_nodes[4] = {2, 3, 6, 7};
    char text_a[8192];
    char text_b[8192];
    char output_base[1024];
    char output_path[1100];
    CcxModel model_a;
    CcxModel model_b;
    CcxAnalysisSpec spec_a;
    CcxAnalysisSpec spec_b;
    CcxStaticResult result_a;
    CcxStaticResult result_b;
    CcxEigenResult eigen_a;
    CcxEigenResult eigen_b;
    CcxError error;
    ccx_int node7;
    double local7[3];
    double roundtrip7[3];
    double max_disp_diff = 0.0;
    double max_force_diff = 0.0;
    size_t offset = 0;
    int status;
    int local_count;
    int i;

    offset += (size_t)snprintf(text_a + offset, sizeof(text_a) - offset,
                               "%s%s", mesh, transform_block);
    offset += (size_t)snprintf(
        text_a + offset, sizeof(text_a) - offset,
        "*BOUNDARY\nXFIX,1,3\n*STEP\n*STATIC\n*CLOAD\n"
        "2,1,1.\n3,1,1.\n6,1,1.\n7,1,1.\n"
        "*NODE PRINT,NSET=NALL,GLOBAL=YES\nU,RF\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n");
    if (with_frequency) {
        snprintf(text_a + offset, sizeof(text_a) - offset,
                 "*STEP\n*FREQUENCY\n2\n*END STEP\n");
    }
    ccx_error_init(&error);
    ccx_model_init(&model_a);
    ccx_analysis_spec_init(&spec_a);
    ccx_static_result_init(&result_a);
    ccx_eigen_result_init(&eigen_a);
    ccx_static_result_init(&result_b);
    ccx_eigen_result_init(&eigen_b);
    status = parse_solid_case(name, text_a, &model_a, &spec_a, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    if (with_frequency) {
        status = ccx_analyze_eigen(&model_a, &spec_a, &eigen_a, &error);
    } else {
        status = ccx_analyze_static(&model_a, &spec_a, &result_a, &error);
    }
    SOLID_REQUIRE(status == CCX_OK, error.message);
    offset = (size_t)snprintf(text_b, sizeof(text_b),
                              "%s*BOUNDARY\nXFIX,1,3\n"
                              "*STEP\n*STATIC\n*CLOAD\n",
                              mesh);
    for (i = 0; i < 4; ++i) {
        ccx_int node_index = ccx_model_find_node(&model_a, loaded_nodes[i]);
        double local_load[3] = {1.0, 0.0, 0.0};
        double global_load[3];

        ccx_model_node_transform_local_to_global(
            &model_a, node_index, local_load, global_load);
        offset += (size_t)snprintf(
            text_b + offset, sizeof(text_b) - offset,
            "%d,1,%.16g\n%d,2,%.16g\n%d,3,%.16g\n",
            loaded_nodes[i], global_load[0], loaded_nodes[i],
            global_load[1], loaded_nodes[i], global_load[2]);
    }
    offset += (size_t)snprintf(text_b + offset, sizeof(text_b) - offset,
                               "*END STEP\n");
    if (with_frequency) {
        snprintf(text_b + offset, sizeof(text_b) - offset,
                 "*STEP\n*FREQUENCY\n2\n*END STEP\n");
    }
    ccx_model_init(&model_b);
    ccx_analysis_spec_init(&spec_b);
    ccx_error_init(&error);
    status = parse_solid_case(name, text_b, &model_b, &spec_b, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    if (with_frequency) {
        status = ccx_analyze_eigen(&model_b, &spec_b, &eigen_b, &error);
    } else {
        status = ccx_analyze_static(&model_b, &spec_b, &result_b, &error);
    }
    SOLID_REQUIRE(status == CCX_OK, error.message);
    if (with_frequency) {
        SOLID_REQUIRE(eigen_a.has_preload_result &&
                          eigen_b.has_preload_result &&
                          eigen_a.mode_count >= 2 &&
                          eigen_b.mode_count >= 2,
                      "预载频率算例应返回预载结果与两阶模态");
        for (i = 0; i < (int)((size_t)model_a.node_count * 3); ++i) {
            double diff = fabs(eigen_a.preload_result.displacements[i] -
                               eigen_b.preload_result.displacements[i]);
            if (diff > max_disp_diff) {
                max_disp_diff = diff;
            }
        }
        SOLID_CHECK(max_disp_diff < 1.0e-9,
                    "变换模型与等效整体载荷模型的静力预载位移应一致");
        for (i = 0; i < 2; ++i) {
            double scale = fmax(fabs(eigen_b.eigenvalues[i]), 1.0);
            SOLID_CHECK(fabs(eigen_a.eigenvalues[i] -
                             eigen_b.eigenvalues[i]) < 1.0e-8 * scale,
                        "预载后变换模型与整体模型的特征值应一致");
        }
    } else {
        for (i = 0; i < (int)((size_t)model_a.node_count * 3); ++i) {
            double diff = fabs(result_a.displacements[i] -
                               result_b.displacements[i]);
            double force_diff = fabs(result_a.internal_forces[i] -
                                     result_b.internal_forces[i]);

            if (diff > max_disp_diff) {
                max_disp_diff = diff;
            }
            if (force_diff > max_force_diff) {
                max_force_diff = force_diff;
            }
        }
        SOLID_CHECK(max_disp_diff < 1.0e-9 && max_force_diff < 1.0e-8,
                    "变换模型与等效整体载荷模型的位移和内力应一致");
        SOLID_CHECK(result_a.max_free_residual < 1.0e-8,
                    "变换模型自由节点平衡残差过大");
        node7 = ccx_model_find_node(&model_a, 7);
        ccx_model_node_transform_global_to_local(
            &model_a, node7, &result_a.displacements[node7 * 3], local7);
        ccx_model_node_transform_local_to_global(&model_a, node7, local7,
                                                 roundtrip7);
        SOLID_CHECK(fabs(roundtrip7[0] - result_a.displacements[node7 * 3]) <
                            1.0e-12 &&
                        fabs(roundtrip7[1] -
                             result_a.displacements[node7 * 3 + 1]) < 1.0e-12 &&
                        fabs(roundtrip7[2] -
                             result_a.displacements[node7 * 3 + 2]) < 1.0e-12,
                    "节点整体/局部向量旋回应为精确逆变换");
    }
    if (!with_frequency) {
        snprintf(output_base, sizeof(output_base), "%s/%s", g_solid_workdir,
                 name);
        status = ccx_output_write_results(&model_a, &spec_a, &result_a,
                                          output_base, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        snprintf(output_path, sizeof(output_path), "%s.dat", output_base);
        local_count = stage123_count_local_rows(output_path);
        SOLID_CHECK(local_count == 16,
                    "GLOBAL=NO 位移/反力块应为 8 个变换节点写出局部标记行");
    }
    ccx_eigen_result_free(&eigen_b);
    ccx_static_result_free(&result_b);
    ccx_analysis_spec_free(&spec_b);
    ccx_model_free(&model_b);
    ccx_eigen_result_free(&eigen_a);
    ccx_static_result_free(&result_a);
    ccx_analysis_spec_free(&spec_a);
    ccx_model_free(&model_a);
}

/*
 * 检查圆柱局部坐标下的 *EQUATION 约束在局部自由度语义下生效。
 * 使用带端面固定与局部径向载荷的 C3D8 立方体，约束节点 2 与 3 的
 * 局部第 1 自由度相等并核对求解后的局部位移相等。
 */
static void stage123_equation_local(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*NSET,NSET=XFIX\n1,4,5,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*TRANSFORM,NSET=NALL,TYPE=C\n0.,0.,0.,1.,0.,0.\n"
        "*BOUNDARY\nXFIX,1,3\n*EQUATION\n2\n2,1,1.,3,1,-1.\n"
        "*STEP\n*STATIC\n*CLOAD\n6,1,1.\n7,1,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int node2;
    ccx_int node3;
    double local2[3];
    double local3[3];
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("s123_equation.inp", input, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    node3 = ccx_model_find_node(&model, 3);
    ccx_model_node_transform_global_to_local(
        &model, node2, &result.displacements[node2 * 3], local2);
    ccx_model_node_transform_global_to_local(
        &model, node3, &result.displacements[node3 * 3], local3);
    SOLID_CHECK(fabs(local2[0] - local3[0]) < 1.0e-10 &&
                    result.max_free_residual < 1.0e-8,
                "*EQUATION 在变换节点上应按局部自由度分量满足");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 阶段123数值测试入口：圆柱/矩形局部变换静力一致性、预载频率快照、
 * 局部输出标记与变换节点 *EQUATION。
 */
void test_stage123_transform_cases(void)
{
    stage123_cube_pair(
        "s123_cyl_static.inp",
        "*TRANSFORM,TYPE=C,NSET=NALL\n0.,0.,0.,1.,0.,0.\n", 0);
    stage123_cube_pair(
        "s123_rect_static.inp",
        "*TRANSFORM,TYPE=R,NSET=NALL\n1.,1.,0.,0.,1.,0.\n", 0);
    stage123_cube_pair(
        "s123_cyl_preload.inp",
        "*TRANSFORM,TYPE=C,NSET=NALL\n0.,0.,0.,1.,0.,0.\n", 1);
    stage123_equation_local();
}
