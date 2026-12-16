#include "test_core_common.h"

/*
 * 模态动力 *BASE MOTION 解析基础模型：SPRING2 连接节点 1、2 的 1 自由度，
 * 节点 1 的 1～3 自由度与节点 2 的 2～3 自由度固定为零，节点 2 带点质量。
 */
static const char *const modal_base_parser_model =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n"
    "1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n"
    "2,2\n"
    "*SPRING,ELSET=ES\n"
    "1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n"
    "1,1,3\n2,2,3\n";

/* 步前定义的两条时间振幅曲线。 */
static const char *const modal_base_parser_amplitudes =
    "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
    "*AMPLITUDE,NAME=A2\n0.,0.,2.,0.5\n";

/* 前导频率存储分析步。 */
static const char *const modal_base_parser_freq_step =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 检查模态动力步内 *BASE MOTION 解析正例：大小写不敏感、DOF/AMPLITUDE/
 * 显式 TYPE=DISPLACEMENT、无数据行、多 DOF 与重复 DOF 后定义覆盖、
 * 与 *CLOAD、*NODE PRINT、*MODAL DAMPING 共存以及不修改模型零约束。
 */
void test_modal_base_motion_modal_parser_positive(void)
{
    static const char *const single_step =
        "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*BASE MOTION,dof=1,amplitude=a1,type=displacement\n"
        "*END STEP\n";
    static const char *const multi_step =
        "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A2,TYPE=DISPLACEMENT\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU,V\n"
        "*MODAL DAMPING\n1,0.02\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    size_t i;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                     modal_base_parser_model,
                     modal_base_parser_amplitudes,
                     modal_base_parser_freq_step, single_step) <
                (int)sizeof(text),
            "构造模态动力基础运动正例输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_base_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_modal_dynamic && spec.previous_frequency_storage &&
              spec.step_count == 2,
          "两分析步输入应解析为频率存储步后接模态动力步");
    CHECK(spec.steady_base_motion_count == 1 &&
              spec.steady_base_motions[0].dof == 1 &&
              spec.steady_base_motions[0].amplitude_index == 0 &&
              spec.steady_base_motions[0].acceleration == 0,
          "模态动力基础运动应保存 DOF、振幅索引与 DISPLACEMENT 类型");
    CHECK(ccx_model_has_nonzero_constraint(&model) == 0,
          "模态动力基础运动不应修改模型全局零约束");
    for (i = 0; i < (size_t)model.constraint_count; ++i) {
        int slot;

        for (slot = 0; slot < 6; ++slot) {
            if ((model.constraints[i].dof_mask &
                 (1U << (unsigned int)slot)) != 0) {
                CHECK(model.constraints[i].prescribed[slot] == 0.0 &&
                          model.constraints[i].amplitude_index[slot] == -1,
                      "基础运动步内既有固定约束仍应保持零值与无振幅");
            }
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                     modal_base_parser_model,
                     modal_base_parser_amplitudes,
                     modal_base_parser_freq_step, multi_step) <
                (int)sizeof(text),
            "构造模态动力多方向基础运动输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_base_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_base_motion_count == 2 &&
              spec.steady_base_motions[0].dof == 1 &&
              spec.steady_base_motions[0].amplitude_index == 1 &&
              spec.steady_base_motions[0].acceleration == 0 &&
              spec.steady_base_motions[1].dof == 2 &&
              spec.steady_base_motions[1].amplitude_index == 0 &&
              spec.steady_base_motions[1].acceleration == 0,
          "同一 DOF 后定义应覆盖前定义，不同 DOF 应分别保存");
    CHECK(model.load_count == 1 && spec.node_print_u && spec.node_print_v &&
              spec.modal_damping_defined && !spec.modal_damping_rayleigh &&
              spec.modal_damping_range_count == 1,
          "基础运动应与模态动力集中力、节点打印及模态阻尼共存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查模态动力步 *BASE MOTION 解析错误边界：缺省/显式 ACCELERATION、
 * 非法 TYPE、缺/非法 DOF、缺/未知/空 AMPLITUDE、未知选项、重复选项、
 * 数据行、关键字位于 *MODAL DYNAMIC 之前与频率存储步内均明确报错。
 */
void test_modal_base_motion_modal_parser_errors(void)
{
    static const char *const modal_bodies[][2] = {
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1\n",
         "仅支持显式 TYPE=DISPLACEMENT"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n",
         "TYPE=ACCELERATION"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=velocity\n", "TYPE 只支持"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=\n", "关键字选项"},
        {"*BASE MOTION,AMPLITUDE=A1,TYPE=DISPLACEMENT\n", "缺少 DOF"},
        {"*BASE MOTION,DOF=0,AMPLITUDE=A1,TYPE=DISPLACEMENT\n",
         "DOF 必须为 1 到 3"},
        {"*BASE MOTION,DOF=4,AMPLITUDE=A1,TYPE=DISPLACEMENT\n",
         "DOF 必须为 1 到 3"},
        {"*BASE MOTION,DOF=1.5,AMPLITUDE=A1,TYPE=DISPLACEMENT\n",
         "DOF 必须为 1 到 3"},
        {"*BASE MOTION,DOF=1,TYPE=DISPLACEMENT\n", "缺少 AMPLITUDE"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=NOPE,TYPE=DISPLACEMENT\n",
         "不存在的振幅"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=,TYPE=DISPLACEMENT\n",
         "关键字选项"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT,FOO=1\n",
         "不支持选项"},
        {"*BASE MOTION,DOF=1,DOF=2,AMPLITUDE=A1,TYPE=DISPLACEMENT\n",
         "关键字选项重复"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n1,2\n",
         "不接受数据行"}
    };
    static const char *const outside_steps[][2] = {
        {"*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
         "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n*END STEP\n",
         "仅支持 *STEADY STATE DYNAMICS 或 *MODAL DYNAMIC"},
        {"*STEP\n*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
         "*MODAL DYNAMIC\n0.01,0.1\n*END STEP\n",
         "仅支持 *STEADY STATE DYNAMICS 或 *MODAL DYNAMIC"}
    };
    char text[4096];
    int i;

    for (i = 0; i < (int)(sizeof(modal_bodies) / sizeof(modal_bodies[0]));
         ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s%s"
                         "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n%s*END STEP\n",
                         modal_base_parser_model,
                         modal_base_parser_amplitudes,
                         modal_base_parser_freq_step,
                         modal_bodies[i][0]) < (int)sizeof(text),
                "构造模态动力基础运动错误输入失败");
        expect_parse_failure("modal_base_bad.inp", text,
                             modal_bodies[i][1]);
    }
    for (i = 0; i < (int)(sizeof(outside_steps) /
                          sizeof(outside_steps[0]));
         ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s%s",
                         modal_base_parser_model,
                         modal_base_parser_amplitudes,
                         outside_steps[i][0]) < (int)sizeof(text),
                "构造模态动力基础运动位置错误输入失败");
        expect_parse_failure("modal_base_pos_bad.inp", text,
                             outside_steps[i][1]);
    }
}

/*
 * 检查基础运动请求生命周期和模型入口校验：清空/释放复位数组；
 * 模态动力请求类型为 ACCELERATION 或非模态/稳态步携带基础运动时
 * 模型校验明确报错。
 */
void test_modal_base_motion_modal_spec_lifecycle(void)
{
    static const char *const modal_step =
        "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_analysis_spec_init(&spec);
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 1, 0, 0,
                                                   &error) == CCX_OK &&
              spec.steady_base_motion_count == 1,
          "追加位移型基础运动请求应成功");
    ccx_analysis_spec_clear_steady_base_motions(&spec);
    CHECK(spec.steady_base_motion_count == 0 &&
              spec.steady_base_motions == NULL &&
              spec.steady_base_motion_capacity == 0,
          "清空基础运动请求应释放数组并复位");
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 2, 0, 0,
                                                   &error) == CCX_OK,
          "再次追加基础运动请求应成功");
    ccx_analysis_spec_free(&spec);
    CHECK(spec.steady_base_motion_count == 0 &&
              spec.steady_base_motions == NULL,
          "释放分析请求应清理模态动力基础运动记录");

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                     modal_base_parser_model,
                     modal_base_parser_amplitudes,
                     modal_base_parser_freq_step, modal_step) <
                (int)sizeof(text),
            "构造模态动力基础运动校验输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_base_validate.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    spec.steady_base_motions[0].acceleration = 1;
    ccx_error_init(&error);
    status = ccx_analysis_validate_model(&model, &spec, &error);
    CHECK(status != CCX_OK &&
              strstr(error.message, "TYPE=DISPLACEMENT") != NULL,
          "模态动力基础运动 ACCELERATION 请求应被模型校验明确拒绝");
    spec.steady_base_motions[0].acceleration = 0;
    spec.has_modal_dynamic = 0;
    ccx_error_init(&error);
    status = ccx_analysis_validate_model(&model, &spec, &error);
    CHECK(status != CCX_OK &&
              strstr(error.message, "仅支持 *STEADY STATE DYNAMICS 或 "
                                    "*MODAL DYNAMIC") != NULL,
          "非模态/稳态分析携带基础运动应被模型校验明确拒绝");
    spec.has_modal_dynamic = 1;
    ccx_error_init(&error);
    status = ccx_analysis_validate_model(&model, &spec, &error);
    CHECK(status == CCX_OK,
          "模态动力基础运动请求应通过模型入口校验");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查模态动力步内 *BOUNDARY,AMPLITUDE 解析正反例：已有零约束覆盖、
 * 节点集展开、同值幂等、模型全局零约束保持不变；不存在振幅、未固定
 * 目标自由度、全局非零约束、非有限值与 HARMONIC=YES 稳态已有限制报错。
 */
void test_modal_boundary_override_parser(void)
{
    static const char *const positive_step =
        "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*BOUNDARY,AMPLITUDE=A1\n1,1,1,1.\n"
        "*BOUNDARY,AMPLITUDE=A2\nNALL,2,2,0.5\n"
        "*BOUNDARY,amplitude=a1\n1,1,1,1.\n"
        "*END STEP\n";
    static const char *const nonzero_model =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n1,1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n2,1,1,0.5\n";
    static const char *const body_errors[][2] = {
        {"*BOUNDARY,AMPLITUDE=NOPE\n1,1,1,1.\n", "不存在的振幅"},
        {"*BOUNDARY,AMPLITUDE=A1\n2,1,1,0.5\n", "未在模型中固定"},
        {"*BOUNDARY,AMPLITUDE=A1\n1,1,1,nan\n", "数值"},
        {"*BOUNDARY,AMPLITUDE=A1\n1,1,1,1.\n*BOUNDARY,AMPLITUDE=A2\n"
         "1,1,1,0.5\n", "重复定义冲突"}
    };
    static const char *const harmonic_yes_step =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY,AMPLITUDE=A1\n1,1,1,0.5\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    size_t i;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                     modal_base_parser_model,
                     modal_base_parser_amplitudes,
                     modal_base_parser_freq_step, positive_step) <
                (int)sizeof(text),
            "构造模态动力指定位移正例输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_bdy_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_boundary_override_count == 3 &&
              spec.steady_boundary_overrides[0].node_index == 0 &&
              spec.steady_boundary_overrides[0].dof == 1 &&
              spec.steady_boundary_overrides[0].amplitude_index == 0 &&
              spec.steady_boundary_overrides[0].value == 1.0 &&
              spec.steady_boundary_overrides[1].node_index == 0 &&
              spec.steady_boundary_overrides[1].dof == 2 &&
              spec.steady_boundary_overrides[1].amplitude_index == 1 &&
              spec.steady_boundary_overrides[1].value == 0.5 &&
              spec.steady_boundary_overrides[2].node_index == 1 &&
              spec.steady_boundary_overrides[2].dof == 2 &&
              spec.steady_boundary_overrides[2].amplitude_index == 1 &&
              spec.steady_boundary_overrides[2].value == 0.5,
          "模态动力指定位移覆盖应保存节点、自由度、振幅索引与数值并幂等去重");
    CHECK(ccx_model_has_nonzero_constraint(&model) == 0,
          "模态动力指定位移覆盖不应修改模型全局零约束");
    for (i = 0; i < (size_t)model.constraint_count; ++i) {
        int slot;

        for (slot = 0; slot < 6; ++slot) {
            if ((model.constraints[i].dof_mask &
                 (1U << (unsigned int)slot)) != 0) {
                CHECK(model.constraints[i].prescribed[slot] == 0.0 &&
                          model.constraints[i].amplitude_index[slot] == -1,
                      "指定位移覆盖步内既有固定约束仍应保持零值与无振幅");
            }
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(body_errors) / sizeof(body_errors[0]); ++i) {
        REQUIRE(snprintf(text, sizeof(text),
                         "%s%s%s*STEP\n*MODAL DYNAMIC\n0.01,0.1\n%s"
                         "*END STEP\n",
                         modal_base_parser_model,
                         modal_base_parser_amplitudes,
                         modal_base_parser_freq_step,
                         body_errors[i][0]) < (int)sizeof(text),
                "构造模态动力指定位移错误输入失败");
        expect_parse_failure("modal_bdy_error.inp", text, body_errors[i][1]);
    }
    {
        static const char *const override_step =
            "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n"
            "*BOUNDARY,AMPLITUDE=A1\n2,1,1,1.\n*END STEP\n";

        REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         nonzero_model, modal_base_parser_amplitudes,
                         modal_base_parser_freq_step, override_step) <
                    (int)sizeof(text),
                "构造模态动力全局非零覆盖输入失败");
        expect_parse_failure("modal_bdy_nonzero.inp", text, "全局非零");
    }
    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                     modal_base_parser_model,
                     modal_base_parser_amplitudes,
                     modal_base_parser_freq_step, harmonic_yes_step) <
                (int)sizeof(text),
            "构造稳态 HARMONIC=YES 振幅边界输入失败");
    expect_parse_failure("modal_bdy_harmonic.inp", text,
                         "HARMONIC=YES 指定位移不支持振幅");
}
