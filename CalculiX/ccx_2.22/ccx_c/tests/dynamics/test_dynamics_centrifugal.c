#include "test_dynamics_common.h"

/*
 * 检查动力分析步中的 *DLOAD CENTRIF 解析、振幅关联、显式步正例以及
 * 轴/ω²/密度/函数类别等既有错误边界和动力材料/几何组合拒绝。
 */
void test_dynamics_centrifugal_parser(void)
{
    static const char *const plane_bad_axis =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,1.,0.,0.\n*END STEP\n";
    static const char *const cax_bad_axis =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const cax_bad_center =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.5,0.,0.,0.,1.,0.\n*END STEP\n";
    static const char *const spring_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=E1\n1,1,2\n"
        "*SPRING,ELSET=E1\n10.\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const dashpot_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=E1\n1,1,2\n"
        "*DASHPOT,ELSET=E1\n0.5\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const plastic_input =
        "*NODE\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*PLASTIC\n300.,0.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const nonzero_boundary_input =
        "*NODE\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n2,1,1,0.1\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.01,0.1\n"
                    "*DLOAD\n"
                    "E1,CENTRIF,2.,0.1,0.2,0.3,0.,0.,1.\n"
                    "*END STEP\n"),
                "构造隐式动力 CENTRIF 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_centrif_implicit.inp", text, &model,
                               &spec, &error) == CCX_OK,
                "隐式动力步 CENTRIF 应解析成功");
    DYN_CHECK(spec.has_dynamic && model.dload_count == 1 &&
                  model.dloads[0].kind == CCX_DLOAD_CENTRIF &&
                  model.dloads[0].element_index == 0,
              "隐式动力步应生成一个 CENTRIF 分布载荷记录");
    DYN_CHECK(fabs(model.dloads[0].omega_squared - 2.0) < 1.0e-14,
              "动力 CENTRIF 应保存 ω²");
    DYN_CHECK(fabs(model.dloads[0].center[0] - 0.1) < 1.0e-14 &&
                  fabs(model.dloads[0].center[1] - 0.2) < 1.0e-14 &&
                  fabs(model.dloads[0].center[2] - 0.3) < 1.0e-14,
              "动力 CENTRIF 应保存轴上参考点");
    DYN_CHECK(fabs(model.dloads[0].axis[0]) < 1.0e-14 &&
                  fabs(model.dloads[0].axis[1]) < 1.0e-14 &&
                  fabs(model.dloads[0].axis[2] - 1.0) < 1.0e-14 &&
                  model.dloads[0].amplitude_index == -1,
              "动力 CENTRIF 轴向应归一化且无振幅时振幅索引为 -1");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*AMPLITUDE,NAME=A1\n0.,0.5\n1.,0.5\n",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.01,0.1\n"
                    "*DLOAD,AMPLITUDE=A1\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n"
                    "*END STEP\n"),
                "构造动力 CENTRIF 振幅解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_centrif_amplitude.inp", text, &model,
                               &spec, &error) == CCX_OK,
                "动力步带 *AMPLITUDE 的 CENTRIF 应解析成功");
    DYN_CHECK(model.dload_count == 1 &&
                  model.dloads[0].amplitude_index == 0,
              "动力 CENTRIF 应关联 *DLOAD,AMPLITUDE 曲线");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP,INC=20\n"
                    "*DYNAMIC,EXPLICIT\n"
                    "0.001,0.01\n"
                    "*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n"
                    "*END STEP\n"),
                "构造显式动力 CENTRIF 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_centrif_explicit.inp", text, &model,
                               &spec, &error) == CCX_OK,
                "显式动力步 CENTRIF 应解析成功");
    DYN_CHECK(spec.dynamic_explicit && model.dload_count == 1 &&
                  model.dloads[0].kind == CCX_DLOAD_CENTRIF,
              "显式动力步应记录 CENTRIF 与显式标志");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,0.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                "构造动力 ω² 为零输入失败");
    expect_parse_error("dyn_centrif_zero_omega.inp", text, "ω²",
                       "动力 CENTRIF 的 ω² 为零应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,-2.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                "构造动力负 ω² 输入失败");
    expect_parse_error("dyn_centrif_negative_omega.inp", text, "ω²",
                       "动力 CENTRIF 的 ω² 为负应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,0.\n*END STEP\n"),
                "构造动力零轴向输入失败");
    expect_parse_error("dyn_centrif_zero_axis.inp", text, "轴向",
                       "动力 CENTRIF 轴向为零应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.\n*END STEP\n"),
                "构造动力 CENTRIF 缺字段输入失败");
    expect_parse_error("dyn_centrif_short.inp", text, "9",
                       "动力 CENTRIF 字段不足应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n"
                    "E1,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                "构造动力重复 CENTRIF 输入失败");
    expect_parse_error("dyn_centrif_duplicate.inp", text, "多个",
                       "动力步同一单元重复 CENTRIF 应明确报错");
    expect_parse_error("dyn_centrif_plane_axis.inp", plane_bad_axis, "平面",
                       "动力平面单元 CENTRIF 轴不平行 z 应明确报错");
    expect_parse_error("dyn_centrif_cax_axis.inp", cax_bad_axis, "y 轴",
                       "动力轴对称单元 CENTRIF 轴不平行 y 应明确报错");
    expect_parse_error("dyn_centrif_cax_center.inp", cax_bad_center, "r=0",
                       "动力轴对称单元 CENTRIF 轴上点 x 非零应明确报错");
    expect_parse_error("dyn_centrif_spring.inp", spring_input, "只作用于",
                       "动力弹簧单元 CENTRIF 应明确报错");
    expect_parse_error("dyn_centrif_dashpot.inp", dashpot_input, "只作用于",
                       "动力阻尼器单元 CENTRIF 应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n"
                    "*EL FILE\nCENT\n*END STEP\n"),
                "构造动力 EL FILE CENT 拒绝输入失败");
    expect_parse_error("dyn_centrif_el_file_cent.inp", text, "CENT",
                       "动力 *EL FILE,CENT 应明确报错");
    status = run_dyn_case("dyn_centrif_plastic.inp", plastic_input, &model,
                          &spec, &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "PLASTIC") != NULL,
              "动力 CENTRIF 与 *PLASTIC 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP,NLGEOM\n*DYNAMIC\n0.001,0.01\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                "构造动力 CENTRIF 与 NLGEOM 组合输入失败");
    status = run_dyn_case("dyn_centrif_nlgeom.inp", text, &model, &spec,
                          &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
              "动力 CENTRIF 与 NLGEOM 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    status = run_dyn_case("dyn_centrif_nonzero_bc.inp",
                          nonzero_boundary_input, &model, &spec, &result,
                          &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "非零") != NULL,
              "动力 CENTRIF 与非零指定位移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力步 *DLOAD CENTRIF 的单自由度桁架解析响应：
 * 常值阶跃隐式响应（位移、速度、反力、应变能）、振幅斜坡与等价集中力
 * 一致性、初始条件叠加、阻尼一致性、静力预载后自由振动、显式等价性
 * 以及显式首步初始加速度。
 */
void test_dynamics_centrifugal_truss_response(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const constant_step =
        "*STEP\n"
        "*DYNAMIC,ALPHA=0.,DIRECT\n"
        "0.001,0.05\n"
        "*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT\n"
        "U,V,RF\n"
        "*EL FILE\n"
        "ENER\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxModel reference_model;
    CcxAnalysisSpec reference_spec;
    CcxError error;
    double omega = sqrt(375.0);
    double time = 0.05;
    double static_u = 0.016;
    double analytic_u;
    double analytic_v;
    double cos_phase;
    double ramp_u;
    double ramp_v;
    double constant_u;
    double max_diff;
    double energy_sum;
    int status;
    ccx_int last;

    snprintf(text, sizeof(text), "%s%s", base, constant_step);
    status = run_dyn_case("dyn_centrif_truss_implicit.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    cos_phase = cos(omega * time);
    analytic_u = static_u * (1.0 - cos_phase);
    analytic_v = static_u * omega * sin(omega * time);
    last = result.dynamic_output_count - 1;
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.dynamic_increment_count == 50 &&
                  result.dynamic_output_count == 50,
              "离心常值桁架隐式动力应完成 50 个增量并保存快照");
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "离心常值阶跃位移应与 ρω²L³/(3E)(1-cos ωt) 一致");
    DYN_CHECK(fabs(result.dynamic_velocities[
                      (size_t)last * (size_t)model.node_count * 6 + 6] -
                  analytic_v) <= 5.0e-3 * fabs(analytic_v),
              "离心常值阶跃末态速度应与解析速度一致");
    DYN_CHECK(fabs(result.reactions[0] + 6.0 * (1.0 - cos_phase)) <=
                  2.0e-3 * fabs(6.0 * (1.0 - cos_phase)),
              "离心常值阶跃固定端反力应等于一致质量惯性项与外力之差");
    DYN_CHECK(result.dynamic_energies != NULL,
              "动力离心算例请求 *EL FILE,ENER 后应保存应变能");
    if (result.dynamic_energies != NULL) {
        energy_sum = result.dynamic_energies[
                         (size_t)last * (size_t)model.node_count] +
                     result.dynamic_energies[
                         (size_t)last * (size_t)model.node_count + 1];
        DYN_CHECK(fabs(energy_sum -
                       0.5 * 250.0 * result.displacements[3] *
                           result.displacements[3]) <=
                      1.0e-8 * fmax(1.0, energy_sum),
                  "离心动力应变能应等于 0.5*u^T*K*u");
    }
    constant_u = result.displacements[3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 振幅斜坡：与同幅值、同曲线的等价节点集中力响应一致。 */
    snprintf(text, sizeof(text),
             "%s*AMPLITUDE,NAME=RAMP\n0.,0.\n0.05,1.\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.05\n"
             "*DLOAD,AMPLITUDE=RAMP\n"
             "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_ramp.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ramp_u = result.displacements[3];
    ramp_v = result.dynamic_velocities[
        (size_t)(result.dynamic_output_count - 1) * 12 + 6];
    DYN_CHECK(fabs(ramp_u - constant_u) > 1.0e-5,
              "振幅斜坡离心响应应不同于常值阶跃响应");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*AMPLITUDE,NAME=RAMP\n0.,0.\n0.05,1.\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.05\n"
             "*CLOAD,AMPLITUDE=RAMP\n2,1,4.\n*END STEP\n",
             base);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_dyn_case("dyn_centrif_truss_ramp_cload.inp", text,
                          &reference_model, &reference_spec, &reference,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    last = reference.dynamic_output_count - 1;
    DYN_CHECK(fabs(reference.displacements[3] - ramp_u) < 1.0e-10 &&
                  fabs(reference.dynamic_velocities[
                          (size_t)last * 12 + 6] - ramp_v) < 1.0e-10,
              "振幅斜坡离心响应应与等价节点集中力响应一致");
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&reference_model);

    /* 初始位移和初始速度叠加。 */
    snprintf(text, sizeof(text),
             "%s*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n2,1,0.1\n"
             "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,1.\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.05\n"
             "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
             "*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_initial.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    analytic_u = static_u * (1.0 - cos_phase) + 0.1 * cos_phase +
                 sin(omega * time) / omega;
    analytic_v = static_u * omega * sin(omega * time) -
                 0.1 * omega * sin(omega * time) + cos(omega * time);
    last = result.dynamic_output_count - 1;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "离心载荷与初始位移/速度叠加位移应与解析解一致");
    DYN_CHECK(fabs(result.dynamic_velocities[
                      (size_t)last * (size_t)model.node_count * 6 + 6] -
                  analytic_v) <= 2.0e-3 * fabs(analytic_v),
              "离心载荷与初始位移/速度叠加速度应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* Rayleigh 质量阻尼与初始条件下与等价节点集中力响应一致。 */
    snprintf(text, sizeof(text),
             "%s*DAMPING,ALPHA=2.\n"
             "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,0.5\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.05\n"
             "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
             "*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_damped.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    max_diff = fabs(result.displacements[3]);
    snprintf(text, sizeof(text),
             "%s*DAMPING,ALPHA=2.\n"
             "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,0.5\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.05\n"
             "*CLOAD\n2,1,4.\n*END STEP\n",
             base);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_dyn_case("dyn_centrif_truss_damped_cload.inp", text,
                          &reference_model, &reference_spec, &reference,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(max_diff > 1.0e-6 &&
                  fabs(result.displacements[3] -
                       reference.displacements[3]) < 1.0e-10,
              "阻尼离心响应应与等价节点集中力响应一致");
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&reference_model);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 静力离心预载后接动力自由振动：初始位移为静力解 0.016。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\n"
             "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.05\n*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_preload.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    last = result.dynamic_output_count - 1;
    DYN_CHECK(spec.has_preload && spec.preload_dload_count == 1 &&
                  fabs(result.displacements[3] -
                       static_u * cos(omega * time)) <=
                      5.0e-4 * static_u,
              "静力离心预载后动力自由振动应始于静力位移 0.016");
    DYN_CHECK(fabs(result.dynamic_velocities[
                      (size_t)last * (size_t)model.node_count * 6 + 6] +
                  static_u * omega * sin(omega * time)) <=
                  2.0e-3 * fabs(static_u * omega * sin(omega * time)),
              "静力离心预载后动力末态速度应与解析自由振动一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式常值离心与等价节点集中力一致。 */
    snprintf(text, sizeof(text),
             "%s*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0005,0.02\n"
             "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
             "*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_explicit.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_explicit && result.dynamic_increment_count == 40 &&
                  fabs(result.displacements[3]) > 1.0e-5,
              "显式离心常值响应应完成 40 个增量且位移非零");
    max_diff = result.displacements[3];
    snprintf(text, sizeof(text),
             "%s*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0005,0.02\n"
             "*CLOAD\n2,1,4.\n*END STEP\n",
             base);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_dyn_case("dyn_centrif_truss_explicit_cload.inp", text,
                          &reference_model, &reference_spec, &reference,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    last = reference.dynamic_output_count - 1;
    DYN_CHECK(fabs(reference.displacements[3] - max_diff) < 1.0e-10 &&
                  fabs(reference.dynamic_velocities[
                          (size_t)last * 12 + 6]) > 1.0e-5,
              "显式离心响应应与等价节点集中力响应一致");
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&reference_model);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 极小刚度显式单步：首步位移验证初始加速度由离心载荷与一致质量给出。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1.e-6,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.001\n"
             "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
             "*END STEP\n");
    status = run_dyn_case("dyn_centrif_truss_explicit_a0.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.dynamic_increment_count == 1 &&
                  fabs(result.displacements[3] - 3.0e-6) <=
                      1.0e-3 * 3.0e-6,
              "显式离心首步位移应为 0.5*h^2*F/M，验证初始加速度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力 CENTRIF 在实体（C3D8/C3D8R）、轴对称（CAX4/CAX4R）、
 * 偏移梁（B32）和偏移壳（S4）中的等效节点载荷与静力装配一致，
 * 并核对解析合力与偏移力矩。
 */
void test_dynamics_centrifugal_element_loads(void)
{
    static const char *const solid_prefix_format =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nNALL,1,2\n"
        "2,3,3\n3,3,3\n4,3,3\n5,3,3\n6,3,3\n7,3,3\n8,3,3\n";
    static const char *const cax_prefix_format =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNALL,1,1\n2,2,2\n3,2,2\n4,2,2\n";
    static const char *const beam_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,"
        "OFFSET1=0.25,OFFSET2=0.1\n"
        "0.1,0.2\n0.,0.,-1.\n"
        "*BOUNDARY\n1,1,2\n1,4,6\n2,1,6\n3,1,6\n";
    static const char *const shell_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.25\n0.1\n"
        "*BOUNDARY\n1,1,2\n1,4,6\n2,1,6\n3,1,6\n4,1,6\n";
    static const char *const solid_static_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const solid_dynamic_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const cax_static_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n*END STEP\n";
    static const char *const cax_dynamic_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n*END STEP\n";
    static const char *const beam_static_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const beam_dynamic_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const shell_static_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const shell_dynamic_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    char prefix[4096];
    double force[3];
    double moment[3];
    double r_perp;
    double beam_force;
    double shell_e = 0.25 * 0.1;

    snprintf(prefix, sizeof(prefix), solid_prefix_format, "C3D8");
    compare_centrifugal_static_dynamic("dyn_centrif_c3d8", prefix,
                                        solid_static_step,
                                        solid_dynamic_step, 1.0e-9, force,
                                        moment,
                                        "C3D8 动力离心节点力/力矩应与静力一致");
    DYN_CHECK(fabs(force[0] + 3.0) < 1.0e-8 &&
                  fabs(force[1] + 3.0) < 1.0e-8 &&
                  fabs(force[2]) < 1.0e-8,
              "C3D8 离心合力应为 ρω²V(xc,yc,0)=(-3,-3,0) 的反力");

    snprintf(prefix, sizeof(prefix), solid_prefix_format, "C3D8R");
    compare_centrifugal_static_dynamic("dyn_centrif_c3d8r", prefix,
                                        solid_static_step,
                                        solid_dynamic_step, 1.0e-9, force,
                                        moment,
                                        "C3D8R 动力离心节点力/力矩应与静力一致");
    DYN_CHECK(fabs(force[0] + 3.0) < 1.0e-8 &&
                  fabs(force[1] + 3.0) < 1.0e-8 &&
                  fabs(force[2]) < 1.0e-8,
              "C3D8R 离心合力应与解析体力合力一致");

    snprintf(prefix, sizeof(prefix), cax_prefix_format, "CAX4");
    compare_centrifugal_static_dynamic("dyn_centrif_cax4", prefix,
                                        cax_static_step, cax_dynamic_step,
                                        1.0e-9, force, moment,
                                        "CAX4 动力离心节点力应与静力一致");
    DYN_CHECK(fabs(force[0] + 28.0 * 3.14159265358979323846) < 1.0e-8 &&
                  fabs(force[1]) < 1.0e-8,
              "CAX4 离心径向合力应为 2πρω²∫r²drdz=28π 的反力");

    snprintf(prefix, sizeof(prefix), cax_prefix_format, "CAX4R");
    compare_centrifugal_static_dynamic("dyn_centrif_cax4r", prefix,
                                        cax_static_step, cax_dynamic_step,
                                        1.0e-9, force, moment,
                                        "CAX4R 动力离心节点力应与静力一致");
    DYN_CHECK(fabs(force[0] + 28.0 * 3.14159265358979323846) < 1.0e-8 &&
                  fabs(force[1]) < 1.0e-8,
              "CAX4R 离心径向合力应与解析体力合力一致");

    compare_centrifugal_static_dynamic("dyn_centrif_b32_offset", beam_prefix,
                                        beam_static_step, beam_dynamic_step,
                                        1.0e-9, force, moment,
                                        "偏移 B32 动力离心节点力/力矩应与静力一致");
    r_perp = sqrt(0.025 * 0.025 + 0.02 * 0.02);
    beam_force = 2.0 * 0.1 * 0.2 * 2.0 * 3.0 * r_perp;
    DYN_CHECK(fabs(force[0] + 0.24) < 1.0e-8 &&
                  fabs(force[1] - 0.0048) < 1.0e-8 &&
                  fabs(force[2]) < 1.0e-8 &&
                  fabs(moment[0] + 0.00012) < 1.0e-8 &&
                  fabs(moment[1] + 0.006) < 1.0e-8 &&
                  fabs(moment[2]) < 1.0e-8 &&
                  fabs(beam_force - 0.08 * 3.0 * r_perp) < 1.0e-12,
              "偏移 B32 离心合力与力矩应由重心偏移半径解析确定");

    compare_centrifugal_static_dynamic("dyn_centrif_s4_offset", shell_prefix,
                                        shell_static_step,
                                        shell_dynamic_step, 1.0e-9, force,
                                        moment,
                                        "偏移 S4 动力离心节点力/力矩应与静力一致");
    DYN_CHECK(fabs(force[0] + 0.3) < 1.0e-8 &&
                  fabs(force[1] + 0.3) < 1.0e-8 &&
                  fabs(force[2]) < 1.0e-8 &&
                  fabs(moment[0] - shell_e * 0.3) < 1.0e-8 &&
                  fabs(moment[1] + shell_e * 0.3) < 1.0e-8 &&
                  fabs(moment[2]) < 1.0e-8,
              "偏移 S4 离心合力与偏移力矩应与解析值一致");
}

/*
 * 检查动力 *EL PRINT,CENT 的 DAT 输出块、频率和输入 ω² 值（不按时间/振幅
 * 缩放），并验证 CENTRIF 动力步与 S/E/ROT/NT/ENER 输出路径兼容。
 */
void test_dynamics_centrifugal_output(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE FILE\nU,V,ROT,NT,RF\n"
        "*NODE PRINT\nU,V,ROT,NT,RF\n"
        "*EL FILE\nS,E,ENER\n"
        "*EL PRINT\nS,E,CENT\n*END STEP\n";
    static const char *const amplitude_prefix =
        "*AMPLITUDE,NAME=HALF\n0.,0.5\n1.,0.5\n";
    static const char *const amplitude_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*DLOAD,AMPLITUDE=HALF\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT\nU\n*EL PRINT\nCENT\n*END STEP\n";
    char text[8192];
    char base_name[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega_input = 0.0;
    double omega_half = 0.0;
    double dat_values[6];
    double omega = sqrt(375.0);
    double analytic_u = 0.016 * (1.0 - cos(omega * 0.02));
    double analytic_strain = analytic_u / 2.0;
    double analytic_stress = 1000.0 * analytic_strain;
    double amplitude_displacement;
    double constant_displacement;
    ccx_int last;
    int status;

    snprintf(text, sizeof(text), "%s%s", base, step);
    status = run_dyn_case("dyn_centrif_output.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.el_print_cent == 1 && spec.el_print_s &&
                  spec.el_print_e && spec.el_file_s && spec.el_file_e &&
                  spec.el_file_ener && spec.node_print_u &&
                  spec.node_print_v && spec.node_print_rf &&
                  spec.node_print_rot && spec.node_print_nt,
              "动力 CENTRIF 步应登记 CENT 与 S/E/ROT/NT/ENER 输出");
    constant_displacement = result.displacements[3];
    DYN_CHECK(fabs(constant_displacement - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "动力 CENT 输出算例位移应与解析解一致");
    snprintf(base_name, sizeof(base_name), "%s/dyn_centrif_output",
             g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_name);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base_name);
    DYN_CHECK(count_lines_with(dat_path,
                               "centrifugal force(element,omega square)") ==
                  20,
              "动力 *EL PRINT,CENT 应按每个快照写出 20 个离心力块");
    DYN_REQUIRE(read_dat_last_centrifugal(dat_path, 1, &omega_input),
                "动力 DAT 应包含单元离心力行");
    DYN_CHECK(fabs(omega_input - 3.0) < 1.0e-12,
              "动力 DAT 离心力应输出输入 ω²=3 而不按振幅缩放");
    DYN_CHECK(file_contains(dat_path, "strains (elem") &&
                  file_contains(dat_path, "stresses (elem") &&
                  file_contains(dat_path, "velocities (vx,vy,vz)") &&
                  file_contains(dat_path, "forces (fx,fy,fz)") &&
                  file_contains(dat_path, "rotations (rotx,roty,rotz)") &&
                  file_contains(dat_path, "temperatures for set"),
              "动力 CENTRIF DAT 应包含 S/E/速度/反力/ROT/NT 块");
    DYN_CHECK(file_contains(frd_path, "DISP") &&
                  file_contains(frd_path, "VELO") &&
                  file_contains(frd_path, "FORC") &&
                  file_contains(frd_path, "STRESS") &&
                  file_contains(frd_path, "TOSTRAIN") &&
                  file_contains(frd_path, "ROT") &&
                  file_contains(frd_path, "NDTEMP") &&
                  file_contains(frd_path, "ENER"),
              "动力 CENTRIF FRD 应包含位移/速度/力/应力/应变/ROT/NT/能量块");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "stresses (elem", 1, 1,
                                          6, dat_values),
                "动力 CENTRIF DAT 应包含单元应力行");
    DYN_CHECK(fabs(dat_values[0] - analytic_stress) <=
                  5.0e-4 * fabs(analytic_stress),
              "动力 CENTRIF 单元应力应与快照位移解析值一致");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "strains (elem", 1, 1, 6,
                                          dat_values),
                "动力 CENTRIF DAT 应包含单元应变行");
    DYN_CHECK(fabs(dat_values[0] - analytic_strain) <=
                  5.0e-4 * fabs(analytic_strain),
              "动力 CENTRIF 单元应变应与快照位移解析值一致");
    last = result.dynamic_output_count - 1;
    DYN_CHECK(result.dynamic_energies != NULL &&
                  result.dynamic_energies[
                      (size_t)last * (size_t)model.node_count] +
                          result.dynamic_energies[
                              (size_t)last * (size_t)model.node_count + 1] >
                      0.0,
              "动力 CENTRIF 能量输出应为正应变能");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", base, amplitude_prefix,
             amplitude_step);
    status = run_dyn_case("dyn_centrif_output_amplitude.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    amplitude_displacement = result.displacements[3];
    DYN_CHECK(fabs(amplitude_displacement -
                   0.5 * constant_displacement) <=
                  1.0e-8 * fabs(constant_displacement),
              "振幅 0.5 的离心位移应等于常值结果的一半");
    snprintf(base_name, sizeof(base_name),
             "%s/dyn_centrif_output_amplitude", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_name);
    DYN_REQUIRE(read_dat_last_centrifugal(dat_path, 1, &omega_half),
                "振幅步 DAT 应包含单元离心力行");
    DYN_CHECK(fabs(omega_half - 3.0) < 1.0e-12 &&
                  count_lines_with(dat_path,
                                   "centrifugal force(element") == 20,
              "振幅步离心力输出仍为输入 ω² 且按快照频率输出");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力步中 *DSLOAD 压力的常值路径、振幅路径以及与 DLOAD 的一致性。
 */
void test_dynamics_dsload_pressure(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n";
    static const char *const constant_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0025,0.05\n"
        "*DSLOAD\nTOP,P,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const dload_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0025,0.05\n"
        "*DLOAD\n1,P2,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const amplitude_prefix =
        "*AMPLITUDE,NAME=HALF\n0.,0.5\n1.,0.5\n";
    static const char *const amplitude_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0025,0.05\n"
        "*DSLOAD,AMPLITUDE=HALF\nTOP,P,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxModel reference_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double constant_displacement;
    double max_ratio_diff = 0.0;
    int i;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix,
                         constant_step) < (int)sizeof(text),
                "构造 DSLOAD 常值动力输入失败");
    status = run_dyn_case("dyn_dsload_constant.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.dynamic_increment_count == 20,
              "DSLOAD 常值动力应完成 20 个增量");
    constant_displacement = result.displacements[4 * 3 + 2];
    DYN_CHECK(fabs(constant_displacement) > 1.0e-8,
              "DSLOAD 常值压力动力位移不应为零");

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix, dload_step) <
                    (int)sizeof(text),
                "构造等价 DLOAD 动力输入失败");
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_dyn_case("dyn_dload_constant.inp", text, &reference_model,
                          &reference_spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.displacements[i] -
                           reference.displacements[i]);
        if (diff > max_ratio_diff) {
            max_ratio_diff = diff;
        }
    }
    for (i = 0; i < model.node_count * 6; ++i) {
        double diff_v = fabs(result.dynamic_velocities[
                                 (size_t)(result.dynamic_output_count - 1) *
                                     (size_t)model.node_count * 6 +
                                 (size_t)i] -
                             reference.dynamic_velocities[
                                 (size_t)(reference.dynamic_output_count - 1) *
                                     (size_t)model.node_count * 6 +
                                 (size_t)i]);
        if (diff_v > max_ratio_diff) {
            max_ratio_diff = diff_v;
        }
    }
    DYN_CHECK(max_ratio_diff < 1.0e-10,
              "DSLOAD 常值压力动力结果应与等价 DLOAD P2 一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&model);
    ccx_model_free(&reference_model);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", prefix,
                         amplitude_prefix, amplitude_step) <
                    (int)sizeof(text),
                "构造 DSLOAD 振幅动力输入失败");
    status = run_dyn_case("dyn_dsload_amplitude.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(result.displacements[4 * 3 + 2] -
                   0.5 * constant_displacement) <=
                  1.0e-9 * fabs(constant_displacement),
              "DSLOAD 常值振幅 0.5 动力位移应等于常值载荷结果的一半");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

