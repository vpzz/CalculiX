#include "test_core_common.h"

/*
 * 阶段123解析测试基础模型：三节点任意方向桁架和 N1/N2 节点集合。
 */
#define S123_MESH                                                            \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,1,0\n3,1,2,0\n"                         \
    "*NSET,NSET=N1\n1,2\n*NSET,NSET=N2\n3\n"                                \
    "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n2,2,3\n"                           \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"                                \
    "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
#define S123_STEP "*STEP\n*STATIC\n*END STEP\n"

/*
 * 检查 *TRANSFORM 与 *NODE PRINT,GLOBAL= 解析正例、局部基矩阵、
 * 多块/预载快照以及位置、字段、类型、重复节点和组合限制负例。
 */
void test_stage123_transform_parser(void)
{
    static const char *const positive =
        S123_MESH
        "*TRANSFORM,TYPE=C,NSET=N1\n0.,0.,0.,1.,0.,0.\n"
        "*TRANSFORM,NSET=N2,TYPE=R\n1.,1.,0.,0.,1.,0.\n"
        "*BOUNDARY\n1,1,3\n3,2,2\n"
        "*EQUATION\n2\n1,1,1.,2,1,-1.\n"
        "*STEP\n*STATIC\n"
        "*NODE PRINT,NSET=N1,GLOBAL=YES\nU,RF\n"
        "*NODE PRINT,NSET=N2\nU\n"
        "*NODE PRINT,NSET=N1,GLOBAL=NO\nU\n*END STEP\n";
    static const char *const preload =
        S123_MESH
        "*TRANSFORM,NSET=N1,TYPE=C\n0.,0.,0.,1.,0.,0.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n"
        "*STEP\n*STATIC\n*NODE PRINT,NSET=N1,GLOBAL=YES\nU\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const unused_node =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,1,0\n3,1,2,0\n4,2,0,0\n"
        "*NSET,NSET=N1\n1,2\n*NSET,NSET=NX\n4\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*TRANSFORM,NSET=NX,TYPE=C\n0.,0.,0.,1.,0.,0.\n"
        "*BOUNDARY\n1,1,3\n" S123_STEP;
    static const char *const bad[] = {
        "*STEP\n*STATIC\n*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,1,0,0\n*END STEP\n",
        "*TRANSFORM,TYPE=C\n0,0,0,1,0,0\n" S123_STEP,
        "*TRANSFORM,NSET=NOPE,TYPE=C\n0,0,0,1,0,0\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=X\n0,0,0,1,0,0\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,1,0\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=C\na,b,c,d,e,f\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,0,0,0\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=R\n0,0,0,1,0,0\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=R\n1,0,0,2,0,0\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,1,0,0\n"
        "*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,0,1,0\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,1,0,0\n1,0,0,1,0,0\n" S123_STEP,
        "*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,1,0,0\n*BOUNDARY\n1,1,3\n"
        "*STEP\n*STATIC\n*NODE PRINT,NSET=N1,GLOBAL=MAYBE\nU\n*END STEP\n",
        "*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,1,0,0\n*BOUNDARY\n1,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
        "*TRANSFORM,NSET=N1,TYPE=C\n0,0,0,1,0,0\n*BOUNDARY\n1,1,3\n"
        "*STEP\n*DYNAMIC,DIRECT\n0.001,0.01\n*END STEP\n"
    };
    static const char *const needles[] = {
        "*TRANSFORM 必须位于所有 *STEP 定义之前",
        "需要 NSET 节点集合",
        "未定义的节点集合",
        "TYPE 仅支持 C 或 R",
        "需要且只能有六个数值",
        "数据必须为六个有限数",
        "圆柱轴线上两点重合",
        "第一方向向量长度为零",
        "第二方向向量与第一方向平行",
        "节点重复定义",
        "只能有一行数据",
        "GLOBAL 仅支持 YES 或 NO",
        "暂不支持几何非线性",
        "暂不支持动力"
    };
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double matrix[9];
    double s = sqrt(0.5);
    ccx_int node1;
    ccx_int node3;
    int status;
    size_t i;

    snprintf(text, sizeof(text), "%s", positive);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s123_transform.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node3 = ccx_model_find_node(&model, 3);
    ccx_model_node_transform_matrix(&model, node1, matrix);
    CHECK(model.transform_count == 2 &&
              model.nodes[node1].transform_index == 0 &&
              model.nodes[ccx_model_find_node(&model, 2)].transform_index == 0 &&
              model.nodes[node3].transform_index == 1,
          "*TRANSFORM 应记录定义数量并把节点关联到对应定义");
    CHECK(fabs(matrix[0]) < 1e-12 && fabs(matrix[2] - 1.0) < 1e-12 &&
              fabs(matrix[3] - 1.0) < 1e-12 && fabs(matrix[7] - 1.0) < 1e-12 &&
              fabs(matrix[1]) < 1e-12 && fabs(matrix[4]) < 1e-12 &&
              fabs(matrix[5]) < 1e-12 && fabs(matrix[6]) < 1e-12 &&
              fabs(matrix[8]) < 1e-12,
          "圆柱轴上节点局部基应按旧回退规则形成 (y,z,x) 排列");
    ccx_model_node_transform_matrix(&model, node3, matrix);
    CHECK(fabs(matrix[0] - s) < 1e-12 && fabs(matrix[3] - s) < 1e-12 &&
              fabs(matrix[1] + s) < 1e-12 && fabs(matrix[4] - s) < 1e-12 &&
              fabs(matrix[8] - 1.0) < 1e-12,
          "矩形变换局部基应由两个输入方向正交归一化得到");
    CHECK(model.constraint_count == 2 && model.equation_count == 1 &&
              spec.node_print_request_count == 3 &&
              spec.node_print_requests[0].global == 1 &&
              spec.node_print_requests[1].global == 0 &&
              spec.node_print_requests[2].global == 0 &&
              spec.node_print_global == 0,
          "*NODE PRINT GLOBAL 缺省局部并按块保存，NSET/约束/方程保持解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s", preload);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s123_preload.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_preload && spec.preload_print.node_print_global == 1 &&
              spec.preload_print.node_print_request_count >= 1 &&
              spec.preload_print.node_print_requests[0].global == 1 &&
              spec.has_frequency,
          "静力预载快照应保存节点打印 GLOBAL 标志并保留变换模型");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s", unused_node);
    status = run_static_text_case("s123_unused_node.inp", text, &model, &spec,
                                  &result, &error);
    CHECK(status != CCX_OK && strstr(error.message, "缺少平动自由度") != NULL,
          "*TRANSFORM 节点缺少平动自由度时应明确报错");
    if (status == CCX_OK) {
        ccx_static_result_free(&result);
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        snprintf(text, sizeof(text), "%s%s", S123_MESH, bad[i]);
        expect_parse_failure("s123_bad.inp", text, needles[i]);
    }
}
