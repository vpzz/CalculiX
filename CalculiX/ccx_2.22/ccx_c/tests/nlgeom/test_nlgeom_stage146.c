#include "test_nlgeom_common.h"

/*
 * 阶段146：两步几何非线性静力 *MODEL CHANGE,TYPE=ELEMENT 元素移除与
 * ADD=WITH STRAIN 重新激活求解及输出测试。
 */
#define S146_NODES                                                            \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,2,0,0\n10,2,1,0\n11,2,0,1\n12,2,1,1\n"                                 \
    "*NSET,NSET=LEFT\n1,4,5,8\n"                                              \
    "*NSET,NSET=FACE1\n2,3,6,7\n"                                             \
    "*NSET,NSET=FACE2\n9,10,11,12\n"
#define S146_PROPS                                                            \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nLEFT,1,3\n"
#define S146_ELEMENTS                                                         \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,11,12,7\n"
#define S146_MESH S146_NODES S146_ELEMENTS S146_PROPS
#define S146_MESH_ONE                                                         \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*NSET,NSET=LEFT\n1,4,5,8\n*NSET,NSET=FACE1\n2,3,6,7\n"                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                     \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nLEFT,1,3\n"

/*
 * 解析并求解两步几何非线性静力元素模型变更算例。
 */
static int s146_run_two_step(const char *name, const char *text,
                             CcxModel *model, CcxAnalysisSpec *spec,
                             CcxStaticResult *first, CcxStaticResult *second,
                             CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(first);
    ccx_static_result_init(second);
    status = parse_nl_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_geometric_static_two_step(model, spec, first, second,
                                                 error);
}

/*
 * 比较两个结果指定节点范围内全部平移位移的最大绝对差。
 */
static double s146_max_diff(const CcxStaticResult *left,
                            const CcxStaticResult *right,
                            ccx_int node_count)
{
    size_t i;
    double maximum = 0.0;

    for (i = 0; i < (size_t)node_count * 3; ++i) {
        double diff = fabs(left->displacements[i] - right->displacements[i]);

        if (diff > maximum) {
            maximum = diff;
        }
    }
    return maximum;
}

/*
 * 解析 FRD 文件并统计网格节点数、网格单元数、各步应力块节点数和步号。
 * path：FRD 路径；mesh_nodes/mesh_elements：网格计数输出；
 * stress_blocks：应力块数量输出；step_numbers、block_nodes：每块步号和
 * 节点数输出数组；max_blocks：数组容量。
 * 返回值：成功读取返回 1，文件或格式错误返回 0。
 */
static int s146_frd_counts(const char *path, int *mesh_nodes,
                           int *mesh_elements, int *stress_blocks,
                           int *step_numbers, int *block_nodes,
                           int max_blocks)
{
    FILE *file = fopen(path, "r");
    char line[512];
    int current_step = 0;
    int in_stress = 0;
    int count = 0;

    if (file == NULL) {
        return 0;
    }
    *mesh_nodes = 0;
    *mesh_elements = 0;
    *stress_blocks = 0;
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "2C") != NULL) {
            sscanf(line, "%*s %d", mesh_nodes);
        } else if (strstr(line, "3C") != NULL) {
            sscanf(line, "%*s %d", mesh_elements);
        } else if (strstr(line, "1PSTEP") != NULL) {
            sscanf(line, "%*s %d", &current_step);
        } else if (strstr(line, " -4  STRESS") != NULL) {
            in_stress = 1;
        } else if (in_stress && line[0] == ' ' && line[1] == '-' &&
                   line[2] == '1') {
            ++count;
        } else if (in_stress && strstr(line, " -3") != NULL) {
            if (*stress_blocks < max_blocks) {
                step_numbers[*stress_blocks] = current_step;
                block_nodes[*stress_blocks] = count;
            }
            ++*stress_blocks;
            count = 0;
            in_stress = 0;
        }
    }
    fclose(file);
    return 1;
}

/*
 * 检查元素移除后结构仍可求解且与单单元模型一致；第二步带当前应变重新
 * 激活单元后与完整双单元模型一致，并检查 FRD 网格/结果节点集及
 * 第二分析步继承第一分析步 *EL FILE 请求。
 */
void test_stage146_element_remove_add_with_strain(void)
{
    static const char *const two_step =
        S146_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\nFACE1,1,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n"
        "*EL FILE\nS,NOE\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\nFACE2,1,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,ADD=WITH STRAIN\n2\n*END STEP\n";
    static const char *const ref_one =
        S146_MESH_ONE
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\nFACE1,1,1.\n*END STEP\n";
    static const char *const ref_full =
        S146_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\nFACE1,1,1.\nFACE2,1,1.\n*END STEP\n";
    CcxModel model;
    CcxModel ref_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec ref_spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxStaticResult ref;
    CcxError error;
    CcxError ref_error;
    char base[1024];
    char frd_path[1100];
    int mesh_nodes = 0;
    int mesh_elements = 0;
    int stress_blocks = 0;
    int step_numbers[8] = {0};
    int block_nodes[8] = {0};
    ccx_int offset;
    double added_stress = 0.0;
    int i;
    int status;

    status = s146_run_two_step("stage146_two_step.inp", two_step, &model,
                               &spec, &first, &second, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.preload_element_change_count == 1 &&
                 spec.preload_element_changes[0].element_index == 1 &&
                 spec.preload_element_changes[0].action ==
                     CCX_ELEMENT_CHANGE_REMOVE &&
                 spec.element_change_count == 1 &&
                 spec.element_changes[0].element_index == 1 &&
                 spec.element_changes[0].action ==
                     CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN,
             "两步元素模型变更记录应分别指向单元 2 的 REMOVE 与 ADD=WITH STRAIN");
    NL_CHECK(first.element_ip_count[0] == 8 &&
                 first.element_ip_count[1] == 0 &&
                 second.element_ip_count[0] == 8 &&
                 second.element_ip_count[1] == 8,
             "第一分析步应移除单元 2，第二分析步应重新激活单元 2");
    status = run_nl_case("stage146_ref_one.inp", ref_one, &ref_model,
                         &ref_spec, &ref, &ref_error);
    NL_REQUIRE(status == CCX_OK, ref_error.message);
    NL_CHECK(s146_max_diff(&first, &ref, 8) < 1.0e-6,
             "移除单元 2 后第一分析步位移应与仅含单元 1 的模型一致");
    NL_CHECK(fabs(first.max_free_residual) < 1.0e-6 &&
                 first.increment_count == 1,
             "移除后剩余结构应无奇异并单增量收敛");
    ccx_static_result_free(&ref);
    ccx_analysis_spec_free(&ref_spec);
    ccx_model_free(&ref_model);

    offset = second.element_ip_offset[1];
    for (i = 0; i < 6; ++i) {
        double value = fabs(second.element_stress[(size_t)offset * 6 +
                                                  (size_t)i]);

        if (value > added_stress) {
            added_stress = value;
        }
    }
    NL_CHECK(added_stress > 1.0e-3,
             "带当前应变激活的单元 2 应产生非零应力");
    status = run_nl_case("stage146_ref_full.inp", ref_full, &ref_model,
                         &ref_spec, &ref, &ref_error);
    NL_REQUIRE(status == CCX_OK, ref_error.message);
    NL_CHECK(s146_max_diff(&second, &ref, 12) < 1.0e-6,
             "第二分析步带应变激活后的最终位移应与含两载荷的完整双单元模型一致");
    NL_CHECK(fabs(second.max_free_residual) < 1.0e-6 &&
                 second.increment_count == 1 &&
                 first.nl_snapshot_count == 1 &&
                 second.nl_snapshot_count == 1,
             "两步各应单增量收敛并保存独立快照");
    ccx_static_result_free(&ref);
    ccx_analysis_spec_free(&ref_spec);
    ccx_model_free(&ref_model);

    snprintf(base, sizeof(base), "%s/stage146_two_step", g_nl_workdir);
    status = ccx_output_write_geometric_two_step_results(
        &model, &spec, &first, &second, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    NL_REQUIRE(s146_frd_counts(frd_path, &mesh_nodes, &mesh_elements,
                               &stress_blocks, step_numbers, block_nodes,
                               8),
               "应能读取阶段146输出 FRD");
    NL_CHECK(mesh_nodes == 8 && mesh_elements == 1,
             "第一分析步移除单元 2 后 FRD 网格应只含 8 个活动节点与 1 个单元");
    NL_CHECK(stress_blocks == 2 && step_numbers[0] == 1 &&
                 step_numbers[1] == 2 && block_nodes[0] == 8 &&
                 block_nodes[1] == 12,
             "FRD 两步应力块应分别输出 8 与 12 个节点并继承 *EL FILE 请求");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查元素模型变更与材料非线性、温度载荷组合及不支持应力-free ADD
 * 的明确拒绝。
 */
void test_stage146_element_change_rejections(void)
{
    static const char *const plastic =
        S146_MESH
        "*MATERIAL,NAME=PL\n*ELASTIC\n1000.,0.3\n*PLASTIC\n10.,0.\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\nFACE1,1,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,ADD=WITH STRAIN\n2\n*END STEP\n";
    static const char *const temperature =
        S146_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\nFACE1,1,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*TEMPERATURE\n2,20.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,ADD=WITH STRAIN\n2\n*END STEP\n";
    static const char *const strain_free =
        S146_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\nFACE1,1,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,ADD,REMOVE\n2\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("stage146_plastic.inp", plastic, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "材料非线性") != NULL,
             "元素模型变更应与材料非线性明确拒绝");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("stage146_temp.inp", temperature, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "温度") != NULL,
             "元素模型变更应与温度载荷明确拒绝");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("stage146_strain_free.inp", strain_free, &model,
                           &spec, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "同时") != NULL,
             "ADD 与 REMOVE 同时指定应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
