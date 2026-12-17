#include "test_dynamics_common.h"

/*
 * 检查 *KINEMATIC 转动耦合在隐式/显式动力中的响应、参考节点质量/转动
 * 惯量投影和显式质量限制。
 */
void test_kinematic_rotational_dynamics(void)
{
    static const char *const b31_implicit_coupled =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.1\n*CLOAD\n3,4,1.\n*END STEP\n";
    static const char *const b31_implicit_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.1\n*CLOAD\n2,4,1.\n*END STEP\n";
    static const char *const s4_explicit_coupled =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=5,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n5,5,1.\n*END STEP\n";
    static const char *const s4_explicit_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n2,5,1.\n*END STEP\n";
    static const char *const b32_explicit_coupled =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n4,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n3\n"
        "*COUPLING,REF NODE=4,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n4,4,1.\n*END STEP\n";
    static const char *const b32_explicit_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n3,4,1.\n*END STEP\n";
    static const char *const b31_explicit =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n3,4,1.\n*END STEP\n";
    static const char *const b31_preload_coupled =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,-0.01\n*END STEP\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*CLOAD\n3,3,0.001\n*END STEP\n";
    static const char *const b31_preload_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,-0.01\n*END STEP\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*CLOAD\n2,3,0.001\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double difference;
    double scale;
    int status;

    /* 隐式 B31 纯转动耦合与直接端部力矩响应一致。 */
    status = run_dyn_case("kin_b31_imp_plain.inp", b31_implicit_plain, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(reference.is_dynamic && !reference.is_explicit,
                "直接 B31 隐式动力标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("kin_b31_imp_coupled.inp", b31_implicit_coupled,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_dynamic && !result.is_explicit,
                "耦合 B31 隐式动力标志错误");
    DYN_CHECK(result.free_dof_count == reference.free_dof_count &&
                  result.free_dof_count == 6,
              "纯转动耦合隐式动力应激活参考节点 3 个转动自由度");
    {
        ccx_int node2 = ccx_model_find_node(&model, 2);
        ccx_int ref = ccx_model_find_node(&model, 3);
        DYN_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                       result.rotations[ref * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[node2 * 3 + 1] -
                           result.rotations[ref * 3 + 1]) < 1.0e-10 &&
                      fabs(result.rotations[node2 * 3 + 2] -
                           result.rotations[ref * 3 + 2]) < 1.0e-10 &&
                      fabs(result.rotations[ref * 3 + 0]) > 1.0e-6,
                  "隐式动力耦合表面节点转角应等于参考节点转角");
    }
    difference = kinematic_dynamic_result_difference(&result, &reference, 2);
    scale = kinematic_dynamic_result_scale(&reference, 2);
    DYN_CHECK(difference <= 1.0e-8 * (scale > 1.0 ? scale : 1.0),
              "隐式 B31 转动耦合动力响应应与直接模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式 S4 纯转动耦合与直接节点力矩响应一致。 */
    status = run_dyn_case("kin_s4_exp_plain.inp", s4_explicit_plain, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(reference.is_explicit, "直接 S4 显式动力标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("kin_s4_exp_coupled.inp", s4_explicit_coupled,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_explicit, "耦合 S4 显式动力标志错误");
    {
        ccx_int node2 = ccx_model_find_node(&model, 2);
        ccx_int ref = ccx_model_find_node(&model, 5);
        DYN_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                       result.rotations[ref * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[node2 * 3 + 1] -
                           result.rotations[ref * 3 + 1]) < 1.0e-10 &&
                      fabs(result.rotations[node2 * 3 + 2] -
                           result.rotations[ref * 3 + 2]) < 1.0e-10 &&
                      fabs(result.rotations[ref * 3 + 1]) > 1.0e-3,
                  "显式动力 S4 耦合表面节点转角应等于参考节点转角");
        difference = kinematic_dynamic_result_difference(&result, &reference,
                                                        4);
        scale = kinematic_dynamic_result_scale(&reference, 4);
        DYN_CHECK(difference <= 1.0e-7 * (scale > 1.0 ? scale : 1.0),
                  "显式 S4 转动耦合动力响应应与直接模型一致");
    }
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式 B32 纯转动耦合与直接端部扭矩响应一致。 */
    status = run_dyn_case("kin_b32_exp_plain.inp", b32_explicit_plain, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(reference.is_explicit, "直接 B32 显式动力标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("kin_b32_exp_coupled.inp", b32_explicit_coupled,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_explicit, "耦合 B32 显式动力标志错误");
    {
        ccx_int tip = ccx_model_find_node(&model, 3);
        ccx_int ref = ccx_model_find_node(&model, 4);
        DYN_CHECK(fabs(result.rotations[tip * 3 + 0] -
                       result.rotations[ref * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[tip * 3 + 1] -
                           result.rotations[ref * 3 + 1]) < 1.0e-10 &&
                      fabs(result.rotations[tip * 3 + 2] -
                           result.rotations[ref * 3 + 2]) < 1.0e-10,
                  "显式动力 B32 耦合表面节点转角应等于参考节点转角");
        difference = kinematic_dynamic_result_difference(&result, &reference,
                                                        3);
        scale = kinematic_dynamic_result_scale(&reference, 3);
        DYN_CHECK(difference <= 1.0e-7 * (scale > 1.0 ? scale : 1.0),
                  "显式 B32 转动耦合动力响应应与直接模型一致");
    }
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 显式路径缺少转动集中质量，应保持既有明确报错。 */
    status = run_dyn_case("kin_b31_exp.inp", b31_explicit, &model, &spec,
                          &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "质量") != NULL,
              "B31 显式动力转动耦合缺少转动集中质量应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 线性静力预载后接隐式动力：组合耦合与直接模型响应一致。 */
    status = run_dyn_case("kin_preload_plain.inp", b31_preload_plain, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(reference.is_dynamic && !reference.is_explicit,
                "直接预载动力标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("kin_preload_coupled.inp", b31_preload_coupled,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_dynamic && !result.is_explicit,
                "耦合预载动力标志错误");
    difference = kinematic_dynamic_result_difference(&result, &reference, 2);
    scale = kinematic_dynamic_result_scale(&reference, 2);
    DYN_CHECK(difference <= 1.0e-8 * (scale > 1.0 ? scale : 1.0) &&
                  scale > 1.0e-8,
              "静力预载后组合耦合隐式动力响应应与直接模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行全部阶段8结构动力学测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
/*
 * 检查 MASS 点质量单元的动力学行为：隐式阶跃与预载自由振动、显式初始加速度
 * 与自由振动、反力以及多点约束质量投影。
 */
void test_mass_dynamics(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n100.\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n";
    char text[4096];
    char base_name[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double analytic_u;
    double analytic_v;
    double amplitude;
    double time = 0.05;
    ccx_int last;
    int status;

    omega = sqrt(100.0 / 2.0);

    /* 隐式阶跃响应：F/k*(1-cos(omega*t))，反力 -k*u。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.05\n"
             "*CLOAD\n2,1,10.\n*NODE PRINT\nU,V,RF\n"
             "*NODE FILE\nU,V,RF\n*EL FILE\nENER\n*END STEP\n", base);
    status = run_dyn_case("mass_dyn_implicit_step.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    analytic_u = 0.1 * (1.0 - cos(omega * time));
    analytic_v = 0.1 * omega * sin(omega * time);
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  1.0e-3 * fabs(analytic_u),
              "MASS 隐式阶跃位移应与解析解一致");
    last = result.dynamic_output_count - 1;
    DYN_CHECK(fabs(result.dynamic_velocities[
                       (size_t)last * (size_t)model.node_count * 6 + 6] -
                  analytic_v) <=
                  1.0e-3 * fabs(analytic_v),
              "MASS 隐式阶跃速度应与解析解一致");
    DYN_CHECK(fabs(result.reactions[0] + 100.0 * analytic_u) <=
                  1.0e-4 * fabs(100.0 * analytic_u),
              "MASS 隐式阶跃固定端反力应为 -k*u");
    DYN_CHECK(result.dynamic_increment_count == 100,
              "MASS 隐式动力步应与固定步长一致");
    snprintf(base_name, sizeof(base_name), "%s/mass_dyn_output",
             g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_name);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base_name);
    DYN_CHECK(file_contains(dat_path, "displacements (vx,vy,vz)") &&
                  file_contains(dat_path, "velocities (vx,vy,vz)") &&
                  file_contains(dat_path, "forces (fx,fy,fz)"),
              "MASS 动力 DAT 应写出位移、速度和反力块");
    DYN_CHECK(file_contains(frd_path, "DISP") &&
                  file_contains(frd_path, "VELO") &&
                  file_contains(frd_path, "FORC") &&
                  file_contains(frd_path, "ENER"),
              "MASS 动力 FRD 应写出位移、速度、反力和能量块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 静力预载后自由振动：u0*cos(omega*t)。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,1,10.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.05\n*END STEP\n", base);
    status = run_dyn_case("mass_dyn_implicit_preload.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    analytic_u = 0.1 * cos(omega * time);
    analytic_v = -0.1 * omega * sin(omega * time);
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  1.0e-3 * fabs(analytic_u),
              "MASS 预载自由振动位移应与解析解一致");
    last = result.dynamic_output_count - 1;
    DYN_CHECK(fabs(result.dynamic_velocities[
                       (size_t)last * (size_t)model.node_count * 6 + 6] -
                  analytic_v) <=
                  1.0e-3 * fabs(analytic_v),
              "MASS 预载自由振动速度应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式单步：u1=0.5*h^2*F/M 验证点质量进入初始加速度。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0001\n"
             "*CLOAD\n2,1,10.\n*END STEP\n", base);
    status = run_dyn_case("mass_dyn_explicit_step.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(result.displacements[3] - 2.5e-8) <= 1.0e-12,
              "MASS 显式单步首位移应为 0.5*h^2*F/M");
    DYN_CHECK(result.dynamic_increment_count == 1,
              "MASS 显式单步应只有一个增量");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式初始速度自由振动：u=(v0/omega)*sin(omega*t)。 */
    snprintf(text, sizeof(text),
             "%s*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,1.\n"
             "*STEP\n*DYNAMIC,EXPLICIT\n0.0005,0.05\n*END STEP\n",
             base);
    status = run_dyn_case("mass_dyn_explicit_free.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    amplitude = 1.0 / omega;
    analytic_u = amplitude * sin(omega * time);
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  2.0e-3 * fabs(analytic_u),
              "MASS 显式自由振动位移应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* *EQUATION 将两个节点质量投影到同一自由方程，响应与总量 2、k=100 一致。 */
    {
        static const char *const equation_base =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
            "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM\n3,2\n"
            "*SPRING,ELSET=ES\n1\n100.\n"
            "*MASS,ELSET=EM\n1.\n"
            "*EQUATION\n2\n2,1,1.,1,1,-1.\n"
            "*BOUNDARY\n1,2,3\n2,2,3\n";
        snprintf(text, sizeof(text),
                 "%s*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.05\n"
                 "*CLOAD\n1,1,10.\n*END STEP\n", equation_base);
        status = run_dyn_case("mass_dyn_equation.inp", text, &model, &spec,
                              &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        analytic_u = 0.1 * (1.0 - cos(omega * time));
        DYN_CHECK(fabs(result.displacements[0] - analytic_u) <=
                      1.0e-3 * fabs(analytic_u) &&
                      fabs(result.displacements[3] - analytic_u) <=
                      1.0e-3 * fabs(analytic_u),
                  "MPC 连接的 MASS 隐式响应应与总质量解析解一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(text, sizeof(text),
                 "%s*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0001\n"
                 "*CLOAD\n1,1,10.\n*END STEP\n", equation_base);
        status = run_dyn_case("mass_dyn_equation_explicit.inp", text,
                              &model, &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(fabs(result.displacements[0] - 2.5e-8) <= 1.0e-12,
                  "MPC 连接的 MASS 显式首位移应使用对角集中质量");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查各向异性三维实体隐式和显式动力路径使用对应 D 矩阵并随刚度变化。
 */
void test_anisotropic_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const iso1000_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const iso2000_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n2000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const aniso1000_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,1000,0,0,1000,0,0,0,500,0,0,0,0,500,0,0,0,0,0,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const aniso2000_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "2000,0,2000,0,0,2000,0,0,0,1000,0,0,0,0,1000,0,0,0,0,0,1000\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int status;

    /* 隐式：各向异性各向同性退化与各向同性结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso1000_material,
             implicit_step);
    status = run_dyn_case("aniso_dyn_imp_iso.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(model.node_count == 8, "隐式各向同性参考应有 8 个节点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso1000_material,
             implicit_step);
    status = run_dyn_case("aniso_dyn_imp_aniso.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    {
        int i;
        for (i = 0; i < model.node_count * 3; ++i) {
            if (fabs(reference.displacements[i]) > scale) {
                scale = fabs(reference.displacements[i]);
            }
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力各向异性各向同性退化位移应与各向同性一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 隐式：刚度加倍各向异性应与 E=2000 各向同性一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso2000_material,
             implicit_step);
    status = run_dyn_case("aniso_dyn_imp_iso2.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso2000_material,
             implicit_step);
    status = run_dyn_case("aniso_dyn_imp_aniso2.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    {
        int i;
        for (i = 0; i < model.node_count * 3; ++i) {
            if (fabs(reference.displacements[i]) > scale) {
                scale = fabs(reference.displacements[i]);
            }
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力各向异性刚度加倍位移应与对应各向同性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_static_result_free(&reference);

    /* 显式：与各向同性退化和刚度加倍对应结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso1000_material,
             explicit_step);
    status = run_dyn_case("aniso_dyn_exp_iso.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso1000_material,
             explicit_step);
    status = run_dyn_case("aniso_dyn_exp_aniso.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    {
        int i;
        for (i = 0; i < model.node_count * 3; ++i) {
            if (fabs(reference.displacements[i]) > scale) {
                scale = fabs(reference.displacements[i]);
            }
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力各向异性各向同性退化位移应与各向同性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_static_result_free(&reference);

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso2000_material,
             explicit_step);
    status = run_dyn_case("aniso_dyn_exp_iso2.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso2000_material,
             explicit_step);
    status = run_dyn_case("aniso_dyn_exp_aniso2.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    {
        int i;
        for (i = 0; i < model.node_count * 3; ++i) {
            if (fabs(reference.displacements[i]) > scale) {
                scale = fabs(reference.displacements[i]);
            }
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力各向异性刚度加倍位移应与对应各向同性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_static_result_free(&reference);
}

/*
 * 检查隐式和显式动力路径中各向异性材料方向变换：带 90 度方向旋转的
 * 正交各向异性材料应与交换 x、y 性质的无方向材料位移一致。
 */
void test_orientation_anisotropic_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const oriented_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DENSITY\n1.\n"
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const swapped_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "2000,300,1000,250,200,3000,400,600,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int i;
    int status;

    /* 隐式 HHT-α。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, swapped_material,
             implicit_step);
    status = run_dyn_case("orientation_dyn_imp_ref.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, oriented_material,
             implicit_step);
    status = run_dyn_case("orientation_dyn_imp_or.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力方向旋转正交各向异性位移应与交换性质材料一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式中心差分。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, swapped_material,
             explicit_step);
    status = run_dyn_case("orientation_dyn_exp_ref.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, oriented_material,
             explicit_step);
    status = run_dyn_case("orientation_dyn_exp_or.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力方向旋转正交各向异性位移应与交换性质材料一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查圆柱材料方向在隐式 HHT-α 和显式中心差分动力路径中的结果：C3D8R
 * 单点柱坐标方向与中心点等价矩形方向的刚度、沙漏和质量相同，动力位移应
 * 一致；该测试同时覆盖圆柱方向在单元刚度逐积分点计算后的动力装配。
 */
void test_cylindrical_orientation_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DENSITY\n1.\n";
    static const char *const cylindrical =
        "*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n"
        "0.,0.,0.,0.,0.,1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const rectangular_center =
        "*ORIENTATION,NAME=OR\n"
        "1.,1.,0.,-1.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int i;
    int status;

    /* 隐式 HHT-α。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rectangular_center, implicit_step);
    status = run_dyn_case("cyl_dyn_imp_ref.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, cylindrical,
             implicit_step);
    status = run_dyn_case("cyl_dyn_imp.inp", text, &model, &spec, &result,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力圆柱方向位移应与等价矩形方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式中心差分。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rectangular_center, explicit_step);
    status = run_dyn_case("cyl_dyn_exp_ref.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, cylindrical,
             explicit_step);
    status = run_dyn_case("cyl_dyn_exp.inp", text, &model, &spec, &result,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力圆柱方向位移应与等价矩形方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查分布方向覆盖单元集在隐式 HHT-α 和显式中心差分动力路径中的逐单元
 * 方向选择，与直接方向定义结果一致。
 */
void test_distribution_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DENSITY\n1.\n";
    static const char *const direct =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const distributed =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int i;
    int status;

    /* 隐式 HHT-α。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, direct,
             implicit_step);
    status = run_dyn_case("distribution_dyn_imp_ref.inp", text, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, distributed,
             implicit_step);
    status = run_dyn_case("distribution_dyn_imp.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力分布方向覆盖元位移应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式中心差分。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, direct,
             explicit_step);
    status = run_dyn_case("distribution_dyn_exp_ref.inp", text, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, distributed,
             explicit_step);
    status = run_dyn_case("distribution_dyn_exp.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力分布方向覆盖元位移应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查工程常数各向异性线弹性的隐式 HHT-α 与显式中心差分动力路径：
 * 各向同性等效工程常数位移与 E、nu 各向同性一致，工程常数与直接方向
 * 及分布方向组合的隐式、显式动力位移一致。
 */
void test_engineering_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const eng_iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,1000.,1000.,0.,0.,0.,500.,500.\n500.\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const eng_material_only =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n600.\n"
        "*DENSITY\n1.\n";
    static const char *const direct_section =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const distributed_section =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int i;
    int status;

    /* 隐式：各向同性等效工程常数与各向同性一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             implicit_step);
    status = run_dyn_case("eng_dyn_imp_iso.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, eng_iso_material,
             implicit_step);
    status = run_dyn_case("eng_dyn_imp_eng.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力各向同性等效工程常数位移应与各向同性一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式：各向同性等效工程常数与各向同性一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             explicit_step);
    status = run_dyn_case("eng_dyn_exp_iso.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, eng_iso_material,
             explicit_step);
    status = run_dyn_case("eng_dyn_exp_eng.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力各向同性等效工程常数位移应与各向同性一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 隐式：工程常数直接方向与分布方向一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             direct_section, implicit_step);
    status = run_dyn_case("eng_dyn_imp_direct.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             distributed_section, implicit_step);
    status = run_dyn_case("eng_dyn_imp_dist.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力工程常数分布方向位移应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式：工程常数直接方向与分布方向一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             direct_section, explicit_step);
    status = run_dyn_case("eng_dyn_exp_direct.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             distributed_section, explicit_step);
    status = run_dyn_case("eng_dyn_exp_dist.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力工程常数分布方向位移应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
