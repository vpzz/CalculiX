#include "test_core_common.h"

/*
 * 稳态频响 *BASE MOTION 解析测试基础模型：SPRING2 连接节点 1、2 的
 * 1 自由度，节点 2 带点质量，节点 1 的 1～3 自由度与节点 2 的 2～3
 * 自由度预先固定为全局零约束。
 */
static const char *const base_motion_model =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
    "*SPRING,ELSET=ES\n1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 步前振幅定义：A1 为随频率线性变化的曲线，A2 为另一条曲线。
 */
static const char *const base_motion_amplitudes =
    "*AMPLITUDE,NAME=A1\n0.,0.,100.,10.\n"
    "*AMPLITUDE,NAME=A2\n0.,1.,50.,0.\n";

/*
 * 频率存储第一分析步文本。
 */
static const char *const base_motion_freq_step =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 在模型中查找指定节点自由度的全局约束状态。
 * model：模型；node_index：节点索引；dof：自由度 1..6；covered：输出
 * 是否存在约束位；prescribed：输出指定位移值；amplitude：输出振幅索引。
 * 返回值：找到包含该节点的约束记录返回 1，否则返回 0。
 */
static int base_motion_find_constraint(const CcxModel *model,
                                       ccx_int node_index, int dof,
                                       int *covered, double *prescribed,
                                       ccx_int *amplitude)
{
    size_t i;

    *covered = 0;
    *prescribed = 0.0;
    *amplitude = -1;
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        const CcxConstraint *constraint = &model->constraints[i];

        if (constraint->node_index != node_index) {
            continue;
        }
        if ((constraint->dof_mask &
             (1U << (unsigned int)(dof - 1))) != 0) {
            *covered = 1;
            *prescribed = constraint->prescribed[dof - 1];
            *amplitude = constraint->amplitude_index[dof - 1];
        }
        return 1;
    }
    return 0;
}

/*
 * 检查 *BASE MOTION 解析正例：默认 ACCELERATION、显式 ACCELERATION、
 * DISPLACEMENT、大小写不敏感选项值与振幅名、DOF=1/2/3、多方向组合、
 * 同一 DOF 重复时后定义覆盖、与阶段65步内 *BOUNDARY 覆盖共存以及
 * 不修改模型全局零约束。
 */
void test_base_motion_parser_positive(void)
{
    static const char *const step_default =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1\n"
        "*END STEP\n";
    static const char *const step_lower =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,dof=2,amplitude=a1,type=displacement\n"
        "*END STEP\n";
    static const char *const step_multi =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A2,TYPE=DISPLACEMENT\n"
        "*BASE MOTION,DOF=3,AMPLITUDE=A1\n"
        "*END STEP\n";
    static const char *const step_duplicate =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A1,TYPE=ACCELERATION\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A2,TYPE=DISPLACEMENT\n"
        "*END STEP\n";
    static const char *const step_with_boundary =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BOUNDARY\n1,1,1,0.25\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A2,TYPE=DISPLACEMENT\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int covered;
    double prescribed;
    ccx_int amplitude;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", base_motion_model,
                     base_motion_amplitudes, base_motion_freq_step,
                     step_default) < (int)sizeof(text),
            "构造默认加速度基础运动输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("base_motion_default.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_base_motion_count == 1 &&
              spec.steady_base_motions[0].dof == 1 &&
              spec.steady_base_motions[0].acceleration == 1 &&
              spec.steady_base_motions[0].amplitude_index == 0 &&
              strcmp(model.amplitudes[0].name, "A1") == 0,
          "缺省 TYPE 应解析为 DOF=1 的 ACCELERATION 并保存振幅索引");
    CHECK(base_motion_find_constraint(&model, 0, 1, &covered, &prescribed,
                                      &amplitude) &&
              covered && prescribed == 0.0 && amplitude == -1 &&
              ccx_model_has_nonzero_constraint(&model) == 0,
          "基础运动不应修改模型全局零约束");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", base_motion_model,
                     base_motion_amplitudes, base_motion_freq_step,
                     step_lower) < (int)sizeof(text),
            "构造小写 DISPLACEMENT 基础运动输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("base_motion_lower.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_base_motion_count == 1 &&
              spec.steady_base_motions[0].dof == 2 &&
              spec.steady_base_motions[0].acceleration == 0 &&
              spec.steady_base_motions[0].amplitude_index == 0,
          "小写选项名和 TYPE=displacement 应大小写不敏感解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", base_motion_model,
                     base_motion_amplitudes, base_motion_freq_step,
                     step_multi) < (int)sizeof(text),
            "构造多方向基础运动输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("base_motion_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_base_motion_count == 3 &&
              spec.steady_base_motions[0].dof == 1 &&
              spec.steady_base_motions[0].acceleration == 1 &&
              spec.steady_base_motions[0].amplitude_index == 0 &&
              spec.steady_base_motions[1].dof == 2 &&
              spec.steady_base_motions[1].acceleration == 0 &&
              spec.steady_base_motions[1].amplitude_index == 1 &&
              spec.steady_base_motions[2].dof == 3 &&
              spec.steady_base_motions[2].acceleration == 1 &&
              spec.steady_base_motions[2].amplitude_index == 0,
          "多个不同 DOF 的基础运动应分别保存方向、振幅和类型");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", base_motion_model,
                     base_motion_amplitudes, base_motion_freq_step,
                     step_duplicate) < (int)sizeof(text),
            "构造重复 DOF 基础运动输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("base_motion_duplicate.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_base_motion_count == 2 &&
              spec.steady_base_motions[0].dof == 1 &&
              spec.steady_base_motions[0].amplitude_index == 1 &&
              spec.steady_base_motions[0].acceleration == 0 &&
              spec.steady_base_motions[1].dof == 2 &&
              spec.steady_base_motions[1].amplitude_index == 0 &&
              spec.steady_base_motions[1].acceleration == 1,
          "同一 DOF 重复基础运动应后定义覆盖前定义且不新增记录");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", base_motion_model,
                     base_motion_amplitudes, base_motion_freq_step,
                     step_with_boundary) < (int)sizeof(text),
            "构造基础运动与步内边界组合输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("base_motion_boundary.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_boundary_override_count == 1 &&
              spec.steady_base_motion_count == 1 &&
              spec.steady_base_motions[0].dof == 1,
          "基础运动与阶段65步内 *BOUNDARY 覆盖应可同时保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *BASE MOTION 分析请求接口：追加、同 DOF 覆盖、非法 dof/振幅/
 * 类型参数拒绝、清空复位以及释放语义。
 */
void test_base_motion_spec_api(void)
{
    CcxAnalysisSpec spec;
    CcxError error;

    ccx_error_init(&error);
    ccx_analysis_spec_init(&spec);
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 1, 0, 1,
                                                   &error) == CCX_OK &&
              spec.steady_base_motion_count == 1 &&
              spec.steady_base_motions[0].dof == 1 &&
              spec.steady_base_motions[0].amplitude_index == 0 &&
              spec.steady_base_motions[0].acceleration == 1,
          "追加基础运动请求应保存方向、振幅与类型");
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 1, 2, 0,
                                                   &error) == CCX_OK &&
              spec.steady_base_motion_count == 1 &&
              spec.steady_base_motions[0].amplitude_index == 2 &&
              spec.steady_base_motions[0].acceleration == 0,
          "同一 DOF 重复追加应覆盖振幅与类型");
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 3, 1, 0,
                                                   &error) == CCX_OK &&
              spec.steady_base_motion_count == 2,
          "不同 DOF 应追加新记录");
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 0, 0, 1,
                                                   &error) != CCX_OK,
          "DOF=0 应明确报错");
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 4, 0, 1,
                                                   &error) != CCX_OK,
          "DOF=4 应明确报错");
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 1, -1, 1,
                                                   &error) != CCX_OK,
          "负振幅索引应明确报错");
    CHECK(ccx_analysis_spec_add_steady_base_motion(&spec, 1, 0, 2,
                                                   &error) != CCX_OK,
          "非 0/1 类型标志应明确报错");
    ccx_analysis_spec_clear_steady_base_motions(&spec);
    CHECK(spec.steady_base_motion_count == 0 &&
              spec.steady_base_motions == NULL &&
              spec.steady_base_motion_capacity == 0,
          "清空基础运动请求应复位数量并释放数组");
    ccx_analysis_spec_add_steady_base_motion(&spec, 2, 0, 1, &error);
    ccx_analysis_spec_free(&spec);
    CHECK(spec.steady_base_motion_count == 0 &&
              spec.steady_base_motions == NULL,
          "释放分析请求应清理基础运动数组");
}

/*
 * 检查 *BASE MOTION 解析错误边界：步外、非稳态分析步（静力、动力、
 * 频率、屈曲）、模态动力步缺省 TYPE（ACCELERATION）拒绝、数据行、
 * 未知选项、缺/非法/重复 DOF、缺/未知/空 AMPLITUDE、非法/空 TYPE、
 * 步结束后出现以及频率存储步中的基础运动均明确报错且不被静默忽略。
 */
void test_base_motion_parser_errors(void)
{
    static const char *const special_bodies[] = {
        "*BASE MOTION,DOF=1,AMPLITUDE=A1\n",
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n*END STEP\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1\n",
        "*STEP\n*STATIC\n1.,1.\n*BASE MOTION,DOF=1,AMPLITUDE=A1\n*END STEP\n",
        "*STEP\n*DYNAMIC\n0.1,1.\n*BASE MOTION,DOF=1,AMPLITUDE=A1\n*END STEP\n",
        "*STEP\n*FREQUENCY\n1\n*BASE MOTION,DOF=1,AMPLITUDE=A1\n*END STEP\n",
        "*STEP\n*BUCKLE\n1\n*BASE MOTION,DOF=1,AMPLITUDE=A1\n*END STEP\n",
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A1\n*END STEP\n"
    };
    static const char *const special_names[] = {
        "base_motion_outside.inp",
        "base_motion_after_end.inp",
        "base_motion_static.inp",
        "base_motion_dynamic.inp",
        "base_motion_frequency.inp",
        "base_motion_buckle.inp",
        "base_motion_modal_dynamic_default.inp"
    };
    static const char *const special_needles[] = {
        "必须位于未结束的 *STEP 内",
        "分析步结束后",
        "仅支持 *STEADY STATE DYNAMICS",
        "仅支持 *STEADY STATE DYNAMICS",
        "仅支持 *STEADY STATE DYNAMICS",
        "仅支持 *STEADY STATE DYNAMICS",
        "仅支持显式 TYPE=DISPLACEMENT"
    };
    static const char *const steady_bodies[][2] = {
        {"*BASE MOTION,AMPLITUDE=A1\n", "缺少 DOF"},
        {"*BASE MOTION,DOF=0,AMPLITUDE=A1\n", "DOF 必须为 1 到 3"},
        {"*BASE MOTION,DOF=4,AMPLITUDE=A1\n", "DOF 必须为 1 到 3"},
        {"*BASE MOTION,DOF=1.5,AMPLITUDE=A1\n", "DOF 必须为 1 到 3"},
        {"*BASE MOTION,DOF=,AMPLITUDE=A1\n", "关键字选项"},
        {"*BASE MOTION,DOF=1,DOF=2,AMPLITUDE=A1\n", "关键字选项重复"},
        {"*BASE MOTION,DOF=1\n", "缺少 AMPLITUDE"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=NOAMP\n", "不存在的振幅"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=\n", "关键字选项"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=VELOCITY\n", "TYPE 只支持"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=\n", "关键字选项"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1,FOO=1\n", "不支持选项"},
        {"*BASE MOTION,DOF=1,AMPLITUDE=A1\n1,2\n", "不接受数据行"}
    };
    char text[4096];
    int i;

    for (i = 0; i < (int)(sizeof(special_bodies) /
                          sizeof(special_bodies[0]));
         ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s%s", base_motion_model,
                         base_motion_amplitudes, special_bodies[i]) <
                    (int)sizeof(text),
                "构造基础运动非稳态错误输入失败");
        expect_parse_failure(special_names[i], text, special_needles[i]);
    }
    for (i = 0; i < (int)(sizeof(steady_bodies) / sizeof(steady_bodies[0]));
         ++i) {
        REQUIRE(snprintf(text, sizeof(text),
                         "%s%s%s*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n%s"
                         "*END STEP\n",
                         base_motion_model, base_motion_amplitudes,
                         base_motion_freq_step, steady_bodies[i][0]) <
                    (int)sizeof(text),
                "构造基础运动解析错误输入失败");
        expect_parse_failure("base_motion_bad.inp", text,
                             steady_bodies[i][1]);
    }
}
