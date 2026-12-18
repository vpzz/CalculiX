#include "test_core_common.h"

/*
 * 阶段135 *PHYSICAL CONSTANTS,NEWTON GRAVITY 与 *DLOAD,NEWTON
 * 解析正例及错误边界测试。
 */
#define S135_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"                                \
    "13,0,0,3\n14,1,0,3\n15,1,1,3\n16,0,1,3\n"                               \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"                          \
    "*ELSET,ELSET=EONE\n1\n"
#define S135_MATERIAL                                                         \
    "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n7.8\n"                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
#define S135_DYN_STEP                                                         \
    "*STEP\n*DYNAMIC\n1.e-4,1.e-2\n*DLOAD\n"
#define S135_DYN_END "*END STEP\n"
#define S135_PRE S135_MESH S135_MATERIAL

/* 检查 NEWTON GRAVITY 与 DLOAD NEWTON 正例解析、字段保存与多目标展开。 */
void test_stage135_newton_parser_positive(void)
{
    static const char *const text_space =
        S135_MESH S135_MATERIAL
        "*PHYSICAL CONSTANTS,newton gravity=66.7\n"
        S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END;
    static const char *const text_compact =
        S135_MESH S135_MATERIAL
        "*PHYSICALCONSTANTS,NEWTONGRAVITY=5.D0\n"
        S135_DYN_STEP "1,NEWTON\n2,NEWTON\n" S135_DYN_END;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage135_positive.inp", text_space, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.newton_gravity_defined == 1 &&
              fabs(model.newton_gravity - 66.7) < 1.0e-12,
          "带空格小写 NEWTON GRAVITY 应保存引力常数 66.7");
    REQUIRE(model.dload_count == 2, "集合 NEWTON 应展开到两个实体单元");
    for (i = 0; i < 2; ++i) {
        const CcxDistributedLoad *load = &model.dloads[i];

        CHECK(load->kind == CCX_DLOAD_NEWTON && load->element_index == i &&
                  load->amplitude_index == -1 && load->load_case == 1 &&
                  load->pressure_node_index == -1,
              "NEWTON 记录应保持 type/element/amplitude/load_case 约定");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage135_positive2.inp", text_compact, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.newton_gravity_defined == 1 &&
              fabs(model.newton_gravity - 5.0) < 1.0e-12,
          "无空格关键字与选项别名应解析 NEWTONGRAVITY=5.D0");
    CHECK(model.dload_count == 2 && model.dloads[0].element_index == 0 &&
              model.dloads[1].element_index == 1,
          "同块多张单元素 NEWTON 卡片应按输入顺序展开");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 NEWTON GRAVITY 与 DLOAD NEWTON 的位置、选项、字段、组合错误边界。 */
void test_stage135_newton_parser_errors(void)
{
    typedef struct S135ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S135ErrorCase;
    static const S135ErrorCase cases[] = {
        {"stage135_phys_after_step.inp",
         S135_PRE "*STEP\n*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n*END STEP\n",
         "必须位于所有 *STEP 之前"},
        {"stage135_phys_data.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n5.\n" S135_DYN_STEP
         "EALL,NEWTON\n" S135_DYN_END, "不接受数据行"},
        {"stage135_phys_missing.inp", S135_PRE "*PHYSICAL CONSTANTS\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END,
         "需要 NEWTON GRAVITY"},
        {"stage135_phys_dup_option.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.,NEWTONGRAVITY=2.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "重复"},
        {"stage135_phys_dup_card.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         "*PHYSICAL CONSTANTS,NEWTON GRAVITY=2.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "重复定义"},
        {"stage135_phys_text.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=abc\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "正的有限数"},
        {"stage135_phys_empty.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "名称=值"},
        {"stage135_phys_zero.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=0.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "正的有限数"},
        {"stage135_phys_negative.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=-1.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "正的有限数"},
        {"stage135_phys_infinite.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.e999\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "正的有限数"},
        {"stage135_phys_nan.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=nan\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "正的有限数"},
        {"stage135_phys_absolute.inp",
         S135_PRE "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=-273.15\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "尚不支持"},
        {"stage135_phys_stefan.inp",
         S135_PRE "*PHYSICAL CONSTANTS,STEFAN BOLTZMANN=5.67e-8\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "尚不支持"},
        {"stage135_phys_unknown.inp",
         S135_PRE "*PHYSICAL CONSTANTS,FOO=1.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "不支持选项"},
        {"stage135_dload_fields.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "EALL,NEWTON,1.\n" S135_DYN_END, "只能有 2 个字段"},
        {"stage135_dload_no_gravity.inp",
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END,
         "需要在 *STEP 之前定义正的"},
        {"stage135_dload_unknown_element.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "99,NEWTON\n" S135_DYN_END, "不存在的单元"},
        {"stage135_dload_unknown_set.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "NOPE,NEWTON\n" S135_DYN_END, "不存在的单元集合"},
        {"stage135_dload_static.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         "*STEP\n*STATIC\n*DLOAD\nEALL,NEWTON\n*END STEP\n",
         "仅支持单分析步隐式线性"},
        {"stage135_dload_explicit.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         "*STEP\n*DYNAMIC,EXPLICIT\n1.e-4,1.e-2\n*DLOAD\nEALL,NEWTON\n"
         "*END STEP\n", "仅支持单分析步隐式线性"},
        {"stage135_dload_nlgeom.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         "*STEP,NLGEOM\n*DYNAMIC\n1.e-4,1.e-2\n*DLOAD\nEALL,NEWTON\n"
         "*END STEP\n", "仅支持单分析步隐式线性"},
        {"stage135_dload_amplitude.inp",
         S135_PRE "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
         "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         "*STEP\n*DYNAMIC\n1.e-4,1.e-2\n*DLOAD,AMPLITUDE=A1\n"
         "EALL,NEWTON\n*END STEP\n", "AMPLITUDE 或 LOAD CASE"},
        {"stage135_dload_loadcase.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         "*STEP\n*DYNAMIC\n1.e-4,1.e-2\n*DLOAD,LOAD CASE=1\n"
         "EALL,NEWTON\n*END STEP\n", "LOAD CASE"},
        {"stage135_dload_op_new.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         "*STEP\n*DYNAMIC\n1.e-4,1.e-2\n*DLOAD,OP=NEW\n"
         "EALL,NEWTON\n*END STEP\n", "尚未支持"},
        {"stage135_dload_duplicate.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "EALL,NEWTON\nEONE,NEWTON\n" S135_DYN_END,
         "多个 NEWTON"},
        {"stage135_dload_missing_density.inp",
         S135_MESH "*MATERIAL,NAME=M0\n*ELASTIC\n1000.,0.3\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M0\n"
         "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "正的 *DENSITY"},
        {"stage135_dload_zero_density.inp",
         S135_MESH "*MATERIAL,NAME=M0\n*ELASTIC\n1000.,0.3\n*DENSITY\n0.\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M0\n"
         "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "密度必须为正"},
        {"stage135_dload_temp_density.inp",
         S135_MESH "*MATERIAL,NAME=MT\n*ELASTIC\n1000.,0.3\n"
         "*DENSITY\n7.8,0.\n1.0,100.\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=MT\n"
         "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "温度相关"},
        {"stage135_dload_shell.inp",
         S135_MESH "*ELEMENT,TYPE=S4,ELSET=ES\n17,1,2,3,4\n"
         "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n7.8\n"
         "*SHELL SECTION,ELSET=ES,MATERIAL=M1\n0.01\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
         "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "17,NEWTON\n" S135_DYN_END,
         "只支持三维实体单元"},
        {"stage135_dload_c3d8i.inp",
         "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
         "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
         "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
         "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n7.8\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
         "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END,
         "只支持三维实体单元"},
        {"stage135_dload_contact.inp",
         S135_PRE "*NSET,NSET=SSN\n1,2,3,4\n"
         "*SURFACE,NAME=SM\n2,S1\n*SURFACE,NAME=SS,TYPE=NODE\nSSN\n"
         "*SURFACE INTERACTION,NAME=SI\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
         "*CONTACT PAIR,INTERACTION=SI,TYPE=NODE TO SURFACE\nSS,SM\n"
         "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         S135_DYN_STEP "EALL,NEWTON\n" S135_DYN_END, "接触"},
        {"stage135_dload_multistep.inp",
         S135_PRE "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
         "*STEP\n*STATIC\n*END STEP\n"
         "*STEP\n*DYNAMIC\n1.e-4,1.e-2\n*DLOAD\nEALL,NEWTON\n"
         "*END STEP\n", "仅支持单分析步隐式线性"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text, cases[i].token);
    }
}
