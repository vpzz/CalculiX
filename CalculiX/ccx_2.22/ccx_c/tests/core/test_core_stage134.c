#include "test_core_common.h"

/*
 * 阶段134 两步线性静力延续与 *CHANGE SOLID SECTION 解析及错误边界测试。
 */
#define S134_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*ELSET,ELSET=EONE\n1\n"                                                  \
    "*NSET,NSET=NLEFT\n1,4,5,8\n"                                             \
    "*NSET,NSET=NRIGHT\n2,3,6,7\n"
#define S134_MATERIALS                                                        \
    "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"                               \
    "*MATERIAL,NAME=M2\n*ELASTIC\n500.,0.3\n"
#define S134_PREFIX                                                           \
    S134_MESH S134_MATERIALS                                                  \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
#define S134_STEP1                                                            \
    "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,25.\n*END STEP\n"
#define S134_STEP2_STATIC "*STEP\n*STATIC\n"

/* 检查两步线性静力解析、快照、载荷约束延续、输出独立和多卡片覆盖。 */
void test_stage134_two_static_parser_positive(void)
{
    static const char *const text =
        S134_PREFIX
        "*BOUNDARY\nNLEFT,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,25.\n"
        "*NODE PRINT,NSET=NALL\nU\n*NODE FILE\nU\n*END STEP\n"
        "*STEP\n*STATIC\n"
        "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n"
        "*CHANGE SOLID SECTION,ELSET=EONE,MATERIAL=M1\n"
        "*CLOAD\nNRIGHT,1,5.\n*BOUNDARY,OP=NEW\nNALL,1,3\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage134_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 2 && spec.static_two_step == 1 &&
              spec.preload_from_static == 1 && spec.has_preload == 1 &&
              spec.has_static == 1,
          "两步 *STATIC 应设置两步线性静力与预载快照标记");
    CHECK(spec.preload_load_count == 4 && model.load_count == 8,
          "第一静力步集中载荷应保存并在第二静力步恢复后追加新载荷");
    CHECK(spec.preload_constraint_count == 4 &&
              model.constraint_count == 8,
          "第一静力步约束快照保留且第二静力步 OP=NEW 清除后替换");
    CHECK(spec.preload_print.node_print_u == 1 &&
              spec.preload_print.node_print_request_count == 1 &&
              spec.preload_print.node_print_requests[0].u == 1,
          "第一静力步 *NODE PRINT U 应保存到快照");
    CHECK(spec.preload_print.node_file_u == 1 &&
              spec.preload_print.node_file_frequency == 1 &&
              spec.node_file_u == 0,
          "第一静力步 *NODE FILE U 应保存且第二静力步输出请求独立");
    CHECK(spec.node_print_rf == 1 && spec.node_print_u == 0 &&
              spec.node_print_request_count == 1 &&
              spec.node_print_requests[0].rf == 1,
          "第二静力步 *NODE PRINT RF 应独立解析");
    CHECK(spec.solid_section_change_count == 2 &&
              strcmp(spec.solid_section_changes[0].elset, "EALL") == 0 &&
              strcmp(spec.solid_section_changes[0].material, "M2") == 0 &&
              strcmp(spec.solid_section_changes[1].elset, "EONE") == 0 &&
              strcmp(spec.solid_section_changes[1].material, "M1") == 0,
          "多张 *CHANGE SOLID SECTION 卡片应按输入顺序保存");
    CHECK(model.sections[0].material_index == 0,
          "解析阶段不应直接修改第一静力步原始截面材料");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查两步线性静力及 *CHANGE SOLID SECTION 的位置、选项和模型错误边界。 */
void test_stage134_two_static_parser_errors(void)
{
    typedef struct S134ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S134ErrorCase;
    static const S134ErrorCase cases[] = {
        {"stage134_change_before_step.inp",
         S134_PREFIX "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n"
         S134_STEP1, "未结束的 *STEP"},
        {"stage134_change_first_step.inp",
         S134_PREFIX "*STEP\n*STATIC\n"
         "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n*END STEP\n",
         "第二线性静力分析步"},
        {"stage134_change_missing.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,MATERIAL=M2\n*END STEP\n",
         "需要 ELSET 和 MATERIAL"},
        {"stage134_change_empty_elset.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=,MATERIAL=M2\n*END STEP\n",
         "名称=值"},
        {"stage134_change_unknown_option.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2,FOO=1\n*END STEP\n",
         "不支持选项"},
        {"stage134_change_orientation.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2,ORIENTATION=O1\n"
         "*END STEP\n", "ORIENTATION"},
        {"stage134_change_data_line.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n1\n*END STEP\n",
         "不接受数据行"},
        {"stage134_change_unknown_elset.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=NOPE,MATERIAL=M2\n*END STEP\n",
         "未定义的单元集合"},
        {"stage134_change_unknown_material.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=NOPE\n*END STEP\n",
         "不存在的材料"},
        {"stage134_change_duplicate_option.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=EALL,ELSET=EONE,MATERIAL=M2\n"
         "*END STEP\n", "重复"},
        {"stage134_change_non_solid.inp",
         S134_MESH S134_MATERIALS
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
         "*ELEMENT,TYPE=S8R,ELSET=ESHELL\n2,1,2,3,4,5,6,7,8\n"
         "*SHELL SECTION,ELSET=ESHELL,MATERIAL=M1\n0.01\n"
         S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=ESHELL,MATERIAL=M2\n*END STEP\n",
         "只支持三维实体单元"},
        {"stage134_change_temp_material.inp",
         S134_MESH
         "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"
         "*MATERIAL,NAME=M2T\n*ELASTIC\n500.,0.3,20.\n400.,0.3,100.\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
         S134_STEP1 S134_STEP2_STATIC
         "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2T\n*STATIC\n"
         "*END STEP\n", "常值线弹性"},
        {"stage134_step2_nlgeom.inp",
         S134_PREFIX S134_STEP1 "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
         "第二分析步暂不支持几何非线性"},
        {"stage134_step2_cload_op_new.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*CLOAD,OP=NEW\nNRIGHT,1,1.\n*END STEP\n", "尚未支持"},
        {"stage134_step2_amplitude.inp",
         S134_PREFIX "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
         S134_STEP1 S134_STEP2_STATIC "*END STEP\n", "*AMPLITUDE"},
        {"stage134_step2_nonlinear_material.inp",
         S134_MESH "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"
         "*MATERIAL,NAME=MPL\n*ELASTIC\n1000.,0.3\n*PLASTIC\n200.,0.\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
         S134_STEP1 S134_STEP2_STATIC "*END STEP\n", "材料非线性"},
        {"stage134_step2_mohr.inp",
         S134_MESH "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"
         "*MATERIAL,NAME=MM\n*ELASTIC\n1000.,0.3\n*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n10.,0.\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
         S134_STEP1 S134_STEP2_STATIC "*END STEP\n", "材料非线性"},
        {"stage134_step2_nonlinear_spring.inp",
         "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
         "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
         "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
         "*STEP\n*STATIC\n*END STEP\n"
         S134_STEP2_STATIC "*END STEP\n", "非线性弹簧"},
        {"stage134_step2_gap.inp",
         "*NODE\n1,0,0,0\n2,0,0,1\n"
         "*ELEMENT,TYPE=GAPUNI,ELSET=G1\n1,1,2\n"
         "*GAP,ELSET=G1\n0.,0.,0.,1.\n"
         "*STEP\n*STATIC\n*END STEP\n"
         S134_STEP2_STATIC "*END STEP\n", "GAPUNI"},
        {"stage134_step2_pretension.inp",
         "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
         "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
         "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
         "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
         "*SURFACE,NAME=S1\n1,S2\n"
         "*PRE-TENSION SECTION,SURFACE=S1,NODE=9\n"
         "*STEP\n*STATIC\n*END STEP\n"
         S134_STEP2_STATIC "*END STEP\n", "预紧"},
        {"stage134_step2_contact.inp",
         S134_PREFIX
         "*NSET,NSET=NSLAV\n5,6,7,8\n"
         "*SURFACE,NAME=SMAST\n1,S2\n"
         "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
         "*SURFACE INTERACTION,NAME=SI1\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
         "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
         "SSLAV,SMAST\n"
         S134_STEP1 S134_STEP2_STATIC "*END STEP\n", "接触或绑定"},
        {"stage134_step2_temperature.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC
         "*TEMPERATURE\nNALL,20.\n*END STEP\n", "温度载荷"},
        {"stage134_step2_visco.inp",
         S134_PREFIX S134_STEP1 "*STEP\n*VISCO,CETOL=1e-4\n*END STEP\n",
         "*VISCO"},
        {"stage134_nlgeom_first_step.inp",
         S134_PREFIX "*STEP,NLGEOM\n*STATIC\n*END STEP\n"
         S134_STEP2_STATIC "*END STEP\n", "几何非线性"},
        {"stage134_third_static_step.inp",
         S134_PREFIX S134_STEP1 S134_STEP2_STATIC "*END STEP\n"
         "*STEP\n*STATIC\n*END STEP\n", "不支持第三个分析步"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text, cases[i].token);
    }
}
