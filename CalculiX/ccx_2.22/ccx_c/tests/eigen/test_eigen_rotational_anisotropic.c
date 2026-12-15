#include "test_eigen_common.h"

/*
 * 检查带转动自由度从节点的 *RIGID BODY 模态、屈曲、预载和壳纯刚体转动
 * 解析频率、预载等价性与振型方程。
 */
void test_rigid_body_rotational_eigen(void)
{
    static const char *const frequency_step =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n10, 1, -0.05\n*END STEP\n";
    static const char *const preload_frequency_step =
        "*STEP\n*STATIC\n*CLOAD\n10, 1, 100.0\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const preload_buckle_step =
        "*STEP\n*STATIC\n*CLOAD\n10, 1, -0.01\n*END STEP\n"
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n10, 1, -0.05\n*END STEP\n";
    static const char *const plain_buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n9, 1, -0.05\n*END STEP\n";
    static const char *const plain_preload_frequency_step =
        "*STEP\n*STATIC\n*CLOAD\n9, 1, 100.0\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const plain_preload_buckle_step =
        "*STEP\n*STATIC\n*CLOAD\n9, 1, -0.01\n*END STEP\n"
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n9, 1, -0.05\n*END STEP\n";
    static const char *const shell_rotation_modal =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,0,0,0\n6,0,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,6\n"
        "*NSET,NSET=ALLS\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
        "*BOUNDARY\n5,1,3\n6,2,3\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double base_omega;
    double base_buckle;
    double base_preload_omega;
    double base_preload_buckle;
    double expected_frequency = 3.2096681251501926;
    double expected_buckling = 0.020561675835602835 / 0.05;
    double max_residual;
    ccx_int tip;
    ccx_int rot;
    ccx_int ref;
    int status;
    size_t i;
    int t;

    /* 普通 B31 悬臂基线。 */
    status = run_beam_case("rb_rot_plain_freq.inp", frequency_step,
                           &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "普通梁模态数量错误");
    base_omega = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("rb_rot_plain_buckle.inp", plain_buckle_step,
                           &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "普通梁屈曲结果数量错误");
    base_buckle = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("rb_rot_plain_preload_freq.inp",
                           plain_preload_frequency_step, &model, &spec,
                           &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    base_preload_omega = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("rb_rot_plain_preload_buckle.inp",
                           plain_preload_buckle_step, &model, &spec,
                           &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    base_preload_buckle = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 端部梁节点刚性体（REF 位于端部 r=0）：频率与普通梁一致且满足方程。 */
    status = run_beam_rigid_case("rb_rot_beam_freq.inp", frequency_step,
                                 1.0, &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "梁端刚性体模态数量错误");
    EIGEN_CHECK(result.free_dof_count == 48,
                "梁端单节点刚性体应保持 48 个自由方程");
    EIGEN_CHECK(fabs(result.omegas[0] - base_omega) <
                    1.0e-8 * base_omega,
                "梁端刚性体频率应与普通梁一致");
    EIGEN_CHECK(fabs(result.omegas[0] - expected_frequency) /
                    expected_frequency < 0.01,
                "梁端刚性体一阶角频率应接近 Euler 梁解析解");
    tip = ccx_model_find_node(&model, 9);
    ref = ccx_model_find_node(&model, 10);
    rot = ccx_model_find_node(&model, 11);
    {
        double scale = 0.0;

        for (i = 0; i < (size_t)model.node_count * 6; ++i) {
            if (fabs(result.mode_shapes[i]) > scale) {
                scale = fabs(result.mode_shapes[i]);
            }
        }
        EIGEN_CHECK(scale > 1.0e-12, "梁端刚性体模态振型不应为零");
        for (i = 0; i < 3; ++i) {
            EIGEN_CHECK(fabs(result.mode_shapes[tip * 6 + 3 + i] -
                             result.mode_shapes[rot * 6 + i]) <
                            1.0e-8 * (scale > 1.0 ? scale : 1.0),
                        "梁端节点转角振型应等于 ROT 广义转角");
            EIGEN_CHECK(fabs(result.mode_shapes[tip * 6 + i] -
                             result.mode_shapes[ref * 6 + i]) <
                            1.0e-8 * (scale > 1.0 ? scale : 1.0),
                        "r=0 时梁端节点平移振型应等于 REF 平移");
        }
        max_residual = 0.0;
        for (i = 0; i < (size_t)model.equation_count; ++i) {
            const CcxMpcEquation *equation = &model.equations[i];
            double residual = 0.0;

            for (t = 0; t < equation->term_count; ++t) {
                const CcxMpcTerm *term = &equation->terms[t];
                residual += term->coefficient *
                            result.mode_shapes[term->node_index * 6 +
                                               term->dof - 1];
            }
            if (fabs(residual) > max_residual) {
                max_residual = fabs(residual);
            }
        }
        EIGEN_CHECK(max_residual < 1.0e-8 * (scale > 1.0 ? scale : 1.0),
                    "梁刚性体模态振型应精确满足平移与转动约束方程");
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* REF 位于原点（r=(1,0,0)）：特征值不变且振型满足方程。 */
    status = run_beam_rigid_case("rb_rot_beam_offset_ref.inp",
                                 frequency_step, 0.0, &model, &spec,
                                 &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "偏移 REF 梁刚性体模态数量错误");
    EIGEN_CHECK(fabs(result.omegas[0] - base_omega) <
                    1.0e-8 * base_omega,
                "REF 偏移不改变梁刚性体模态频率");
    {
        double scale = 0.0;

        for (i = 0; i < (size_t)model.node_count * 6; ++i) {
            if (fabs(result.mode_shapes[i]) > scale) {
                scale = fabs(result.mode_shapes[i]);
            }
        }
        max_residual = 0.0;
        for (i = 0; i < (size_t)model.equation_count; ++i) {
            const CcxMpcEquation *equation = &model.equations[i];
            double residual = 0.0;

            for (t = 0; t < equation->term_count; ++t) {
                const CcxMpcTerm *term = &equation->terms[t];
                residual += term->coefficient *
                            result.mode_shapes[term->node_index * 6 +
                                               term->dof - 1];
            }
            if (fabs(residual) > max_residual) {
                max_residual = fabs(residual);
            }
        }
        EIGEN_CHECK(max_residual < 1.0e-8 * (scale > 1.0 ? scale : 1.0),
                    "偏移 REF 梁刚性体振型仍应满足全部约束方程");
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 梁端刚性体屈曲因子应与普通梁一致并接近 Euler 解析值。 */
    status = run_beam_rigid_case("rb_rot_beam_buckle.inp", buckle_step, 1.0,
                                 &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "梁端刚性体屈曲结果数量错误");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - base_buckle) <
                    1.0e-7 * base_buckle,
                "梁端刚性体屈曲因子应与普通梁一致");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected_buckling) /
                    expected_buckling < 0.01,
                "梁端刚性体屈曲因子应接近 Euler 压杆解析解");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 梁端刚性体静力预载后模态频率应与普通梁预载一致。 */
    status = run_beam_rigid_case("rb_rot_beam_preload_freq.inp",
                                 preload_frequency_step, 1.0, &model, &spec,
                                 &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "梁端刚性体预载模态数量错误");
    EIGEN_CHECK(fabs(result.omegas[0] - base_preload_omega) <
                    1.0e-7 * base_preload_omega,
                "梁端刚性体预载模态频率应与普通梁预载一致");
    EIGEN_CHECK(result.omegas[0] > 2.0 * base_omega,
                "梁端刚性体轴向拉伸预载应提高模态频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 梁端刚性体预载后屈曲因子应与普通梁预载屈曲一致。 */
    status = run_beam_rigid_case("rb_rot_beam_preload_buckle.inp",
                                 preload_buckle_step, 1.0, &model, &spec,
                                 &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "梁端刚性体预载屈曲数量错误");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - base_preload_buckle) <
                    1.0e-6 * fabs(base_preload_buckle),
                "梁端刚性体预载屈曲因子应与普通梁一致");
    EIGEN_CHECK(fabs(result.eigenvalues[0] -
                     (base_buckle - 0.2)) < 1.0e-6,
                "梁端刚性体预载为参考载荷 20% 时屈曲因子应减少 0.2");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳全节点刚体转动解析模态：ω²=k/(ρt∫y²dA+ρt³A/12)。 */
    status = run_eigen_case("rb_rot_shell_modal.inp", shell_rotation_modal,
                            &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "壳刚体转动模态数量错误");
    EIGEN_CHECK(result.free_dof_count == 1,
                "壳纯刚体转动模型应只有一个自由转动方程");
    {
        double mass = 2.0 * 0.1 / 3.0 + 2.0 * 0.001 / 12.0;
        double expected = 100.0 / mass;

        EIGEN_CHECK(fabs(result.eigenvalues[0] - expected) <
                        1.0e-6 * expected,
                    "壳刚体转动特征值应等于弹簧刚度除以平动与转动惯量");
        rot = ccx_model_find_node(&model, 6);
        {
            double q = result.mode_shapes[rot * 6 + 0];
            ccx_int node1 = ccx_model_find_node(&model, 1);
            ccx_int node3 = ccx_model_find_node(&model, 3);
            ccx_int node4 = ccx_model_find_node(&model, 4);

            EIGEN_CHECK(fabs(result.mode_shapes[node1 * 6 + 2]) < 1.0e-12 &&
                            fabs(result.mode_shapes[node3 * 6 + 2] - q) <
                                1.0e-12 &&
                            fabs(result.mode_shapes[node4 * 6 + 2] - q) <
                                1.0e-12,
                        "壳刚体转动振型位移应等于 q×r");
            EIGEN_CHECK(fabs(result.mode_shapes[node3 * 6 + 3] - q) <
                                1.0e-12 &&
                            fabs(result.mode_shapes[node4 * 6 + 4]) <
                                1.0e-12,
                        "壳刚体转动振型转角应等于广义转角 q");
        }
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);


    /* 壳单角节点刚性体与等价无刚性体模型的模态、屈曲和预载频率一致。 */
    {
        static const char *const plain_prefix =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
            "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
            "*BOUNDARY\n1,1,6\n4,1,6\n";
        static const char *const rigid_prefix =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,1,1,0\n6,10,20,30\n"
            "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
            "*NSET,NSET=ONE\n3\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
            "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
            "*BOUNDARY\n1,1,6\n4,1,6\n"
            "*RIGID BODY,NSET=ONE,REF NODE=5,ROT NODE=6\n";
        static const char *const shell_frequency_step =
            "*STEP\n*FREQUENCY\n1\n*END STEP\n";
        static const char *const shell_plain_preload_step =
            "*STEP\n*STATIC\n*CLOAD\n3,1,20.\n*END STEP\n"
            "*STEP\n*FREQUENCY\n1\n*END STEP\n";
        static const char *const shell_rigid_preload_step =
            "*STEP\n*STATIC\n*CLOAD\n5,1,20.\n*END STEP\n"
            "*STEP\n*FREQUENCY\n1\n*END STEP\n";
        double plain_value[2] = {0.0, 0.0};
        double rigid_value[2] = {0.0, 0.0};
        const char *plain_steps[2] = {
            shell_frequency_step, shell_plain_preload_step
        };
        const char *rigid_steps[2] = {
            shell_frequency_step, shell_rigid_preload_step
        };
        int which;

        for (which = 0; which < 2; ++which) {
            snprintf(text, sizeof(text), "%s%s", plain_prefix,
                     plain_steps[which]);
            status = run_eigen_case("rb_rot_shell_plain.inp", text, &model,
                                    &spec, &result, &error);
            EIGEN_REQUIRE(status == CCX_OK, error.message);
            EIGEN_REQUIRE(result.mode_count == 1,
                          "普通壳等价模型应返回 1 个结果");
            plain_value[which] = (which == 0)
                                     ? result.omegas[0]
                                     : result.eigenvalues[0];
            ccx_eigen_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);

            snprintf(text, sizeof(text), "%s%s", rigid_prefix,
                     rigid_steps[which]);
            status = run_eigen_case("rb_rot_shell_rigid.inp", text, &model,
                                    &spec, &result, &error);
            EIGEN_REQUIRE(status == CCX_OK, error.message);
            EIGEN_REQUIRE(result.mode_count == 1,
                          "壳单角刚性体模型应返回 1 个结果");
            rigid_value[which] = (which == 0)
                                     ? result.omegas[0]
                                     : result.eigenvalues[0];
            ccx_eigen_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        EIGEN_CHECK(fabs(rigid_value[0] - plain_value[0]) <
                        1.0e-8 * fabs(plain_value[0]) &&
                        fabs(plain_value[0]) > 0.0,
                    "壳单角刚性体模态频率应与等价无刚性体模型一致");
        EIGEN_CHECK(fabs(rigid_value[1] - plain_value[1]) <
                        1.0e-7 * fabs(plain_value[1]) &&
                        fabs(plain_value[1]) > 0.0,
                    "壳单角刚性体预载模态频率应与等价无刚性体模型一致");
    }
}

/*
 * 检查 *KINEMATIC 转动/组合耦合在模态、屈曲振型和模态 ROT 输出中的行为。
 */
void test_kinematic_rotational_eigen(void)
{
    static const char *const b31_rot_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const b31_rot_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const b31_combined_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n1,6\n";
    static const char *const b31_combined_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const frequency_step =
        "*STEP\n*FREQUENCY\n3\n*END STEP\n";
    static const char *const frequency_one_step =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const output_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=NALL\nROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxEigenResult reference;
    CcxError error;
    char text[4096];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char *dat;
    char *frd;
    double scale;
    int mode;
    int axis;
    int status;

    /* 纯转动耦合 B31 模态自由度、特征值及振型耦合关系。 */
    snprintf(text, sizeof(text), "%s%s", b31_rot_plain, frequency_step);
    status = run_eigen_case("kin_rot_eigen_direct.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 3, "直接 B31 模态数量错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", b31_rot_prefix, frequency_step);
    status = run_eigen_case("kin_rot_eigen.inp", text, &model, &spec, &result,
                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 3, "耦合 B31 模态数量错误");
    EIGEN_CHECK(result.free_dof_count == reference.free_dof_count &&
                    result.free_dof_count == 6,
                "纯转动耦合应激活参考节点 3 个转动自由度并保持 6 个自由方程");
    for (mode = 0; mode < 3; ++mode) {
        EIGEN_CHECK(fabs(result.eigenvalues[mode] -
                          reference.eigenvalues[mode]) <=
                        1.0e-8 * fmax(fabs(reference.eigenvalues[mode]), 1.0),
                    "转动耦合 B31 特征值应与直接模型一致");
    }
    for (mode = 0; mode < result.mode_count; ++mode) {
        const double *shape =
            &result.mode_shapes[(size_t)mode * (size_t)model.node_count * 6];
        double difference = 0.0;

        scale = 0.0;
        for (axis = 0; axis < model.node_count * 6; ++axis) {
            if (fabs(shape[axis]) > scale) {
                scale = fabs(shape[axis]);
            }
        }
        for (axis = 3; axis < 6; ++axis) {
            double d = fabs(shape[1 * 6 + axis] - shape[2 * 6 + axis]);
            if (d > difference) {
                difference = d;
            }
        }
        EIGEN_CHECK(scale > 1.0e-12 && difference <= 1.0e-8 * scale,
                    "每阶转动耦合振型应满足表面节点转角等于参考节点转角");
    }
    ccx_eigen_result_free(&reference);
    /* 模态 ROT 输出：DAT 与 FRD 都应按模态写出耦合节点与参考节点转角。 */
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", b31_rot_prefix, output_step);
    status = run_eigen_case("kin_rot_eigen_output.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "耦合模态输出模型应返回 1 阶");
    snprintf(base, sizeof(base), "%s/kin_rot_eigen_output", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "耦合模态 .dat 读取失败");
    frd = eigen_read_text(frd_path);
    EIGEN_REQUIRE(frd != NULL, "耦合模态 .frd 读取失败");
    {
        static const char *const dat_header =
            "rotations (rotx,roty,rotz) for set NALL and mode 1, eigenvalue";
        ccx_int node_id;
        double values[3];
        double ref_values[3];
        double frd_values[3];
        double frd_ref_values[3];

        EIGEN_CHECK(eigen_count_text(dat, "M O D E") == 1 &&
                        eigen_dat_node_row(dat, dat_header, 1, &node_id,
                                           values) &&
                        node_id == 2 &&
                        eigen_dat_node_row(dat, dat_header, 2, &node_id,
                                           ref_values) &&
                        node_id == 3 &&
                        eigen_close(values[0], ref_values[0], 1.0e-10) &&
                        eigen_close(values[1], ref_values[1], 1.0e-10) &&
                        eigen_close(values[2], ref_values[2], 1.0e-10) &&
                        fabs(values[1]) > 1.0e-12,
                    "耦合模态 DAT ROT 块应写出相等且非零的表面/参考节点转角");
        EIGEN_CHECK(eigen_count_text(frd, "MODAL") == 1 &&
                        eigen_count_text(frd, " -4  ROT         4    1") == 1 &&
                        eigen_frd_node_row(frd, " -4  ROT         4    1", 1,
                                           &node_id, frd_values, 3) &&
                        node_id == 2 &&
                        eigen_frd_node_row(frd, " -4  ROT         4    1", 2,
                                           &node_id, frd_ref_values, 3) &&
                        node_id == 3 &&
                        eigen_close(frd_values[0], frd_ref_values[0], 1.0e-8) &&
                        eigen_close(frd_values[1], frd_ref_values[1], 1.0e-8) &&
                        eigen_close(frd_values[2], frd_ref_values[2], 1.0e-8),
                    "耦合模态 FRD ROT 块应写出相等且非零的表面/参考节点转角");
    }
    free(dat);
    free(frd);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 组合 1～6 耦合模态频率与屈曲因子应与直接模型一致。 */
    snprintf(text, sizeof(text), "%s%s", b31_combined_plain,
             frequency_one_step);
    status = run_eigen_case("kin_comb_eigen_direct.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1, "直接组合模态数量错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", b31_combined_prefix,
             frequency_one_step);
    status = run_eigen_case("kin_comb_eigen.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "组合耦合模态数量错误");
    EIGEN_CHECK(eigen_close(result.eigenvalues[0], reference.eigenvalues[0],
                            1.0e-8) &&
                    eigen_close(result.omegas[0], reference.omegas[0], 1.0e-8),
                "组合平移+转动耦合模态频率应与直接模型一致");
    {
        const double *shape = result.mode_shapes;
        double difference = 0.0;

        scale = 0.0;
        for (axis = 0; axis < model.node_count * 6; ++axis) {
            if (fabs(shape[axis]) > scale) {
                scale = fabs(shape[axis]);
            }
        }
        for (axis = 0; axis < 6; ++axis) {
            double d = fabs(shape[1 * 6 + axis] - shape[2 * 6 + axis]);
            if (d > difference) {
                difference = d;
            }
        }
        EIGEN_CHECK(scale > 1.0e-12 && difference <= 1.0e-8 * scale,
                    "组合耦合模态振型应满足表面节点平移与转动等于参考节点");
    }
    ccx_eigen_result_free(&result);
    ccx_eigen_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 组合耦合屈曲因子与屈曲模态。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n2,1,-0.05\n*END STEP\n",
             b31_combined_plain);
    status = run_eigen_case("kin_comb_buckle_direct.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.is_buckling && reference.mode_count == 1,
                  "直接组合屈曲结果数量或标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n3,1,-0.05\n*END STEP\n",
             b31_combined_prefix);
    status = run_eigen_case("kin_comb_buckle.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.is_buckling && result.mode_count == 1,
                  "组合耦合屈曲结果数量或标志错误");
    EIGEN_CHECK(eigen_close(result.eigenvalues[0], reference.eigenvalues[0],
                            1.0e-8) &&
                    result.eigenvalues[0] > 0.0,
                "组合耦合屈曲因子应与直接模型一致且为正");
    {
        const double *shape = result.mode_shapes;
        double difference = 0.0;

        scale = 0.0;
        for (axis = 0; axis < model.node_count * 6; ++axis) {
            if (fabs(shape[axis]) > scale) {
                scale = fabs(shape[axis]);
            }
        }
        for (axis = 0; axis < 6; ++axis) {
            double d = fabs(shape[1 * 6 + axis] - shape[2 * 6 + axis]);
            if (d > difference) {
                difference = d;
            }
        }
        EIGEN_CHECK(scale > 1.0e-12 && difference <= 1.0e-8 * scale,
                    "组合耦合屈曲振型应满足表面节点平移与转动等于参考节点");
    }
    ccx_eigen_result_free(&result);
    ccx_eigen_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 线性静力预载后接模态：转动/组合耦合与直接模型一致。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,1,-0.05\n*END STEP\n"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n",
             b31_combined_plain);
    status = run_eigen_case("kin_comb_preload_direct.inp", text, &model,
                            &spec, &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1, "直接预载模态数量错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,1,-0.05\n*END STEP\n"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n",
             b31_combined_prefix);
    status = run_eigen_case("kin_comb_preload.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "组合耦合预载模态数量错误");
    EIGEN_CHECK(eigen_close(result.eigenvalues[0], reference.eigenvalues[0],
                            1.0e-8) &&
                    result.eigenvalues[0] > 0.0,
                "线性静力预载后组合耦合模态应与直接模型一致");
    ccx_eigen_result_free(&result);
    ccx_eigen_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查各向异性/正交各向异性三维实体模态、预载模态和屈曲路径使用对应刚度矩阵。
 */
void test_anisotropic_eigen(void)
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
    static const char *const aniso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,1000,0,0,1000,0,0,0,500,0,0,0,0,500,0,0,0,0,0,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const stiff_aniso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "2000,0,2000,0,0,2000,0,0,0,1000,0,0,0,0,1000,0,0,0,0,0,1000\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const ortho_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,1000,0,0,1000,500,500,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const step_frequency =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_preload =
        "*STEP\n*STATIC\n*DLOAD\n1,P2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_buckle =
        "*STEP\n*BUCKLE\n1,1.e-8\n*DLOAD\n1,P2,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    char text[4096];
    double omega_iso;
    double omega_aniso;
    double omega_pre_iso;
    double omega_pre_aniso;
    double lambda_aniso;
    double lambda_buckle_iso;
    double lambda_buckle_aniso;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             step_frequency);
    status = run_eigen_case("aniso_eigen_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向同性参考应返回一个模态");
    omega_iso = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso_material,
             step_frequency);
    status = run_eigen_case("aniso_eigen_aniso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向异性立方体应返回一个模态");
    omega_aniso = result.omegas[0];
    lambda_aniso = result.eigenvalues[0];
    EIGEN_CHECK(fabs(omega_aniso - omega_iso) <=
                    1.0e-8 * fabs(omega_iso),
                "各向异性各向同性退化模态频率应与各向同性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, ortho_material,
             step_frequency);
    status = run_eigen_case("aniso_eigen_ortho.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "正交各向异性立方体应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - omega_iso) <=
                    1.0e-8 * fabs(omega_iso),
                "正交各向异性退化模态频率应与各向同性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, stiff_aniso_material,
             step_frequency);
    status = run_eigen_case("aniso_eigen_stiff.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "刚度加倍各向异性立方体应返回模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 2.0 * lambda_aniso) <=
                    1.0e-6 * fabs(2.0 * lambda_aniso),
                "各向异性刚度加倍应使特征值加倍");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             step_preload);
    status = run_eigen_case("aniso_eigen_pre_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向同性预载模态应返回一个模态");
    omega_pre_iso = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso_material,
             step_preload);
    status = run_eigen_case("aniso_eigen_pre_aniso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向异性预载模态应返回一个模态");
    omega_pre_aniso = result.omegas[0];
    EIGEN_CHECK(fabs(omega_pre_aniso - omega_pre_iso) <=
                    1.0e-7 * fabs(omega_pre_iso),
                "各向异性退化预载模态频率应与各向同性一致");
    EIGEN_CHECK(fabs(omega_pre_aniso - omega_aniso) >
                    1.0e-4 * omega_aniso,
                "静力预载应改变各向异性立方体模态频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material, step_buckle);
    status = run_eigen_case("aniso_buckle_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "各向同性屈曲应返回一个正屈曲因子");
    lambda_buckle_iso = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso_material,
             step_buckle);
    status = run_eigen_case("aniso_buckle_aniso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "各向异性屈曲应返回一个正屈曲因子");
    lambda_buckle_aniso = result.eigenvalues[0];
    EIGEN_CHECK(fabs(lambda_buckle_aniso - lambda_buckle_iso) <=
                    1.0e-7 * fabs(lambda_buckle_iso),
                "各向异性各向同性退化屈曲因子应与各向同性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查模态和预载后模态路径中各向异性材料方向变换：带 90 度方向旋转的
 * 正交各向异性材料应与交换 x、y 性质的无方向材料频率一致。
 */
void test_orientation_anisotropic_eigen(void)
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
    static const char *const step_frequency =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_preload =
        "*STEP\n*STATIC\n*DLOAD\n1,P2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxEigenResult reference;
    CcxError error;
    char text[4096];
    int status;

    snprintf(text, sizeof(text), "%s%s%s", prefix, swapped_material,
             step_frequency);
    status = run_eigen_case("orientation_eigen_ref.inp", text, &model,
                            &spec, &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "交换性质参考模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, oriented_material,
             step_frequency);
    status = run_eigen_case("orientation_eigen_or.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "带方向模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-8 * fabs(reference.omegas[0]),
                "方向旋转正交各向异性模态频率应与交换性质材料一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);

    snprintf(text, sizeof(text), "%s%s%s", prefix, swapped_material,
             step_preload);
    status = run_eigen_case("orientation_preload_ref.inp", text, &model,
                            &spec, &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "交换性质预载参考模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, oriented_material,
             step_preload);
    status = run_eigen_case("orientation_preload_or.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "带方向预载模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-7 * fabs(reference.omegas[0]),
                "方向旋转正交各向异性预载后模态频率应与交换性质材料一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);
}

/*
 * 检查圆柱材料方向在模态、静力预载后模态和屈曲路径中的结果：C3D8R 单点
 * 柱坐标方向与中心点等价矩形方向的所有刚度、沙漏和预应力一致，因此频率与
 * 屈曲因子应相同；同时未定向材料的频率应不同以确认方向实际生效。
 */
void test_cylindrical_orientation_eigen(void)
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
    static const char *const unoriented =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const step_frequency =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_preload =
        "*STEP\n*STATIC\n*DLOAD\n1,P2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_buckle =
        "*STEP\n*BUCKLE\n1,1.e-8\n*DLOAD\n1,P2,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxEigenResult reference;
    CcxEigenResult base;
    CcxError error;
    double omega_base;
    int status;

    /* 自由振动模态：圆柱方向与中心点矩形方向一致，而未定向结果不同。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rectangular_center, step_frequency);
    status = run_eigen_case("cyl_eigen_rect.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "圆柱方向矩形参考模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, unoriented,
             step_frequency);
    status = run_eigen_case("cyl_eigen_base.inp", text, &model, &spec, &base,
                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(base.mode_count == 1, "未定向参考模态应返回一个模态");
    omega_base = base.omegas[0];
    ccx_eigen_result_free(&base);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, cylindrical,
             step_frequency);
    status = run_eigen_case("cyl_eigen_cyl.inp", text, &model, &spec, &result,
                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "圆柱方向模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-9 * fabs(reference.omegas[0]),
                "圆柱方向模态频率应与中心点等价矩形方向一致");
    EIGEN_CHECK(fabs(result.omegas[0] - omega_base) >
                    1.0e-6 * fabs(omega_base),
                "圆柱材料方向应改变单元刚度与模态频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);

    /* 静力预载后模态。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rectangular_center, step_preload);
    status = run_eigen_case("cyl_preload_rect.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "圆柱方向预载参考模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, cylindrical,
             step_preload);
    status = run_eigen_case("cyl_preload_cyl.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "圆柱方向预载模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-8 * fabs(reference.omegas[0]),
                "圆柱方向预载后模态频率应与等价矩形方向一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);

    /* 屈曲因子。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rectangular_center, step_buckle);
    status = run_eigen_case("cyl_buckle_rect.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "圆柱方向屈曲参考应返回一个屈曲因子");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, cylindrical,
             step_buckle);
    status = run_eigen_case("cyl_buckle_cyl.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "圆柱方向屈曲应返回一个屈曲因子");
    EIGEN_CHECK(result.is_buckling == 1 && reference.is_buckling == 1,
                "圆柱方向屈曲分析应返回屈曲因子");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - reference.eigenvalues[0]) <=
                    1.0e-8 * (1.0 + fabs(reference.eigenvalues[0])),
                "圆柱方向屈曲因子应与等价矩形方向一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);
}
