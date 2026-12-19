#include "test_core_common.h"

/* 两个 C3D8 立方体网格：底面 z=0，上块 z=1..2。 */
static const char *STAGE163_MESH =
    "*NODE\n"
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
    "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
    "1,1,2,3,4,5,6,7,8\n"
    "2,9,10,11,12,13,14,15,16\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";

/*
 * 构造 MORTAR 解析测试输入文本。
 * buffer、size：输出缓冲区与容量；pair_keyword：接触对关键字行；
 * interaction：相互作用块；slave：从面定义块。
 */
static void build_stage163_text(char *buffer, size_t size,
                                const char *pair_keyword,
                                const char *interaction,
                                const char *slave)
{
    snprintf(buffer, size,
             "%s*SURFACE,NAME=SMAST\n1,S2\n%s%s"
             "*STEP\n*STATIC\n*END STEP\n",
             STAGE163_MESH, slave, interaction);
    if (pair_keyword != NULL) {
        char *insert = strstr(buffer, "*STEP\n*STATIC\n*END STEP\n");
        size_t used;
        size_t room;
        int length;

        if (insert == NULL) {
            return;
        }
        used = (size_t)(insert - buffer);
        room = size - used;
        length = snprintf(insert, room, "%sSSLAV,SMAST\n%s",
                          pair_keyword, "*STEP\n*STATIC\n*END STEP\n");
        (void)length;
    }
}

/*
 * 解析并检查正例，返回状态并可供断言检查模型。
 * name、text：输入名与文本；model、spec、error：输出对象。
 * 返回值：解析状态码。
 */
static int parse_stage163(const char *name, const char *text,
                          CcxModel *model, CcxAnalysisSpec *spec,
                          CcxError *error)
{
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_error_init(error);
    return parse_text_case(name, text, model, spec, error);
}

/*
 * 测试 TYPE=MORTAR 正例解析：默认无 *SURFACE BEHAVIOR、LINEAR+HARD
 * 行为与摩擦参数，以及既有 N2S/S2S 类型回归。
 * 无入参；通过断言记录检查结果。
 */
void test_stage163_mortar_parser_positive(void)
{
    static const char *const slave_elem =
        "*SURFACE,NAME=SSLAV\n2,S1\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    build_stage163_text(
        text, sizeof(text),
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\n",
        "*SURFACE INTERACTION,NAME=SI1\n", slave_elem);
    status = parse_stage163("s163_mortar_default.inp", text, &model, &spec,
                            &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.contact_pair_count == 1 &&
              model.contact_pairs[0].type == 4 &&
              strcmp(model.contact_pairs[0].interaction, "SI1") == 0,
          "TYPE=MORTAR 接触对应登记为类型 4");
    CHECK(model.interaction_count == 1 &&
              model.interactions[0].behavior_defined == 0,
          "MORTAR 允许相互作用未定义 *SURFACE BEHAVIOR（默认 HARD）");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    build_stage163_text(
        text, sizeof(text),
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\n",
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7\n"
        "*FRICTION\n0.2,1.E5\n", slave_elem);
    status = parse_stage163("s163_mortar_linear.inp", text, &model, &spec,
                            &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.contact_pairs[0].type == 4 &&
              model.interactions[0].behavior_linear == 1 &&
              fabs(model.interactions[0].normal_stiffness - 1.0e7) < 1.0 &&
              model.interactions[0].friction_defined == 1 &&
              fabs(model.interactions[0].friction_coefficient - 0.2) < 1e-12 &&
              fabs(model.interactions[0].friction_stiffness - 1.0e5) < 1e-6,
          "MORTAR LINEAR 行为与摩擦参数应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    build_stage163_text(
        text, sizeof(text),
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\n",
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n", slave_elem);
    status = parse_stage163("s163_mortar_hard.inp", text, &model, &spec,
                            &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.interactions[0].behavior_hard == 1,
          "MORTAR 显式 HARD 行为应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    build_stage163_text(
        text, sizeof(text),
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n",
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n",
        slave_elem);
    status = parse_stage163("s163_s2s.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.contact_pairs[0].type == 2,
          "既有 SURFACE TO SURFACE 解析应保持回归");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 MORTAR 解析错误边界：未知类型、未知面、缺相互作用、步位置、
 * 节点从面、二维单元面与不支持表面行为；并检查普通网格回归。
 * 无入参；通过断言记录检查结果。
 */
void test_stage163_mortar_parser_errors(void)
{
    static const char *const slave_elem =
        "*SURFACE,NAME=SSLAV\n2,S1\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    build_stage163_text(
        text, sizeof(text),
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=UNKNOWN\n",
        "*SURFACE INTERACTION,NAME=SI1\n", slave_elem);
    expect_parse_failure("s163_unknown_type.inp", text, "TYPE");

    build_stage163_text(
        text, sizeof(text),
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\n",
        "*SURFACE INTERACTION,NAME=SI1\n", slave_elem);
    {
        char *slot = strstr(text, "SSLAV,SMAST");
        if (slot != NULL) {
            memcpy(slot, "SSLAV,NOPEX", 11);
        }
    }
    expect_parse_failure("s163_missing_surface.inp", text, "不存在的面");

    build_stage163_text(
        text, sizeof(text), "*CONTACT PAIR,TYPE=MORTAR\n",
        "*SURFACE INTERACTION,NAME=SI1\n", slave_elem);
    expect_parse_failure("s163_no_interaction.inp", text, "INTERACTION");

    snprintf(text, sizeof(text),
             "%s*SURFACE,NAME=SMAST\n1,S2\n%s"
             "*SURFACE INTERACTION,NAME=SI1\n"
             "*STEP\n*STATIC\n"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\nSSLAV,SMAST\n"
             "*END STEP\n",
             STAGE163_MESH, slave_elem);
    expect_parse_failure("s163_pair_in_step.inp", text, "*STEP");

    snprintf(text, sizeof(text),
             "%s*SURFACE,NAME=SMAST\n1,S2\n"
             "*SURFACE,NAME=SSLAV,TYPE=NODE\n9\n10\n11\n12\n"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\nSSLAV,SMAST\n"
             "*SURFACE INTERACTION,NAME=SI1\n"
             "*STEP\n*STATIC\n*END STEP\n", STAGE163_MESH);
    expect_parse_failure("s163_node_slave.inp", text, "MORTAR");

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n"
             "8,0,2\n*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
             "2,5,6,7,8\n*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
             "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\nSSLAV,SMAST\n"
             "*SURFACE INTERACTION,NAME=SI1\n"
             "*STEP\n*STATIC\n*END STEP\n");
    expect_parse_failure("s163_2d.inp", text, "MORTAR");

    build_stage163_text(
        text, sizeof(text),
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\n",
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=MORTAR\n0.,0.\n",
        slave_elem);
    expect_parse_failure("s163_bad_behavior.inp", text,
                         "PRESSURE-OVERCLOSURE");

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n*END STEP\n",
             STAGE163_MESH);
    status = parse_stage163("s163_empty.inp", text, &model, &spec,
                            &error);
    CHECK(status == CCX_OK && model.contact_pair_count == 0,
          "无接触对模型解析应保持回归");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
