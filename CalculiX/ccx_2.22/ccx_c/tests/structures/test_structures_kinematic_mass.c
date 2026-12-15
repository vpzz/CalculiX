#include "test_structures_common.h"

/*
 * 检查 *KINEMATIC 转动自由度 4～6 在梁/壳节点上的方程生成与错误边界。
 */
void test_kinematic_rotational_input_and_equations(void)
{
    static const char *const type_names[10] = {
        "B31", "B31R", "B32", "B32R", "S3", "S4", "S4R", "S6", "S8", "S8R"
    };
    static const char *const connectivities[10] = {
        "1,2", "1,2", "1,2,3", "1,2,3", "1,2,3", "1,2,3,4",
        "1,2,3,4", "1,2,3,4,5,6", "1,2,3,4,5,6,7,8", "1,2,3,4,5,6,7,8"
    };
    static const char *const beam_section =
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n";
    static const char *const shell_section =
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n";
    static const char *const nodes =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "20,2,0,0\n";
    static const char *const b31_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char text[4096];
    int i;
    int status;

    for (i = 0; i < 10; ++i) {
        int is_beam = (i < 4);
        snprintf(text, sizeof(text),
                 "%s*ELEMENT,TYPE=%s,ELSET=E1\n1,%s\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n%s"
                 "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
                 "*COUPLING,REF NODE=20,SURFACE=TIP,CONSTRAINT NAME=C1\n"
                 "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
                 nodes, type_names[i], connectivities[i],
                 is_beam ? beam_section : shell_section);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_structure_case("kin_rot_type.inp", text, &model, &spec,
                                      &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(model.equation_count == 3 &&
                         model.equations[0].terms[0].node_index == 1 &&
                         model.equations[0].terms[0].dof == 4 &&
                         model.equations[1].terms[0].dof == 5 &&
                         model.equations[2].terms[0].dof == 6,
                     "梁/壳节点转动耦合应生成 3 个整体转动方程");
        STRUCT_CHECK(model.equations[2].terms[1].node_index == 8 &&
                         model.equations[2].terms[1].dof == 6 &&
                         fabs(model.equations[2].terms[1].coefficient + 1.0) <
                             1.0e-12,
                     "转动方程应把表面节点自由度约束到参考节点同向自由度");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 参考节点位于节点面中时跳过参考节点自身，只约束其余表面节点。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SURFACE,TYPE=NODE,NAME=TIP\n2\n3\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n");
    status = parse_structure_case("kin_rot_ref_in_surface.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.equation_count == 3,
                 "含参考节点的节点面应只对其余节点生成转动方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 表面节点转动自由度固定与耦合方程冲突。 */
    snprintf(text, sizeof(text),
             "%s*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n"
             "*BOUNDARY\n2,4,6\n"
             "*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             b31_prefix);
    status = run_structure_case("kin_rot_fixed_dep.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "固定") != NULL,
                 "耦合依赖转动自由度同时被固定边界约束应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 与 *EQUATION 形成循环依赖。 */
    snprintf(text, sizeof(text),
             "%s*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n"
             "*EQUATION\n2\n3,4,1.,2,4,-1.\n"
             "*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             b31_prefix);
    status = run_structure_case("kin_rot_cycle.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "循环") != NULL,
                 "耦合转动方程与 *EQUATION 形成循环依赖应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两个相同耦合块产生重复依赖自由度。 */
    snprintf(text, sizeof(text),
             "%s*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C2\n"
             "*KINEMATIC\n4,6\n"
             "*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             b31_prefix);
    status = run_structure_case("kin_rot_duplicate.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "重复") != NULL,
                 "重复运动耦合依赖自由度应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 耦合转动从节点与 *RIGID BODY 从节点冲突。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*NSET,NSET=TIP\n2\n"
             "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("kin_rot_rigid_conflict.inp", text, &model,
                                  &spec, &error);
    STRUCT_CHECK(status != CCX_OK &&
                     strstr(error.message, "依赖自由度") != NULL,
                 "耦合转动依赖自由度与刚性体冲突应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *KINEMATIC 转动耦合的整体静力解析、直接载荷等价、刚体零应变、
 * 反应力矩和组合平移-转动参考点位置项。
 */
void test_kinematic_rotational_overall(void)
{
    static const char *const beam31_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const beam32_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n4,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n3\n"
        "*COUPLING,REF NODE=4,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const shell4_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=5,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const shell8r_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n9,2,0,0\n"
        "*ELEMENT,TYPE=S8R,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n8,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=9,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const beam31_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const beam32_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n4,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const shell4_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n";
    static const char *const shell8r_plain =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n9,2,0,0\n"
        "*ELEMENT,TYPE=S8R,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n8,1,6\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    char text[4096];
    ccx_int node2;
    ccx_int ref_node;
    int axis;
    int status;

    /* B31 纯转动耦合扭转与直接端部力矩等价。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,4,1.\n*END STEP\n",
             beam31_plain);
    status = run_structure_case("kin_b31_torsion_direct.inp", text, &model,
                                &spec, &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             beam31_prefix);
    status = run_structure_case("kin_b31_torsion_coupled.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 3);
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                      result.rotations[ref_node * 3 + 0]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 1] -
                          result.rotations[ref_node * 3 + 1]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 2] -
                          result.rotations[ref_node * 3 + 2]) < 1.0e-12,
                 "B31 耦合表面节点转动应与参考节点转动相同");
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0]) > 1.0 &&
                     fabs(result.rotations[node2 * 3 + 1]) < 1.0e-10 &&
                     fabs(result.rotations[node2 * 3 + 2]) < 1.0e-10,
                 "B31 纯扭转耦合应只产生绕梁轴的转角");
    STRUCT_CHECK(fabs(result.displacements[node2 * 3 + 0]) < 1.0e-12 &&
                     fabs(result.displacements[node2 * 3 + 1]) < 1.0e-12 &&
                     fabs(result.displacements[node2 * 3 + 2]) < 1.0e-12,
                 "B31 纯转动耦合不应产生平移位移");
    STRUCT_CHECK(fabs(result.reaction_moments[0 * 3 + 0] + 1.0) < 1.0e-8,
                 "B31 固支端扭转反力矩应平衡外加力矩");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "B31 耦合扭转自由方程残差应接近零");
    STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 2, 1) <
                     1.0e-9,
                 "B31 转动耦合扭转结果应与直接端部力矩模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 扭转解析值：矩形截面闭式扭转常数下的 TL/(GJ)。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             beam31_prefix);
    status = run_structure_case("kin_b31_torsion_analytic.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        double j = 0.1406 * 0.1 * 0.1 * 0.1 * 0.1;
        double g = 1000.0 / (2.0 * (1.0 + 0.3));
        double expected = 1.0 / (g * j);
        node2 = ccx_model_find_node(&model, 2);
        ref_node = ccx_model_find_node(&model, 3);
        STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0]) > 0.0 &&
                         fabs(result.rotations[ref_node * 3 + 0] -
                              result.rotations[node2 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.rotations[node2 * 3 + 0] - expected) /
                                 expected < 0.02,
                     "B31 矩形截面耦合扭转角应接近 TL/(GJ)");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B32 纯转动耦合扭转与直接端部力矩等价。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             beam32_plain);
    status = run_structure_case("kin_b32_torsion_direct.inp", text, &model,
                                &spec, &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n4,4,1.\n*END STEP\n",
             beam32_prefix);
    status = run_structure_case("kin_b32_torsion.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 3);
    ref_node = ccx_model_find_node(&model, 4);
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                      result.rotations[ref_node * 3 + 0]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 0]) > 1.0 &&
                     fabs(result.rotations[node2 * 3 + 1]) < 1.0e-10,
                 "B32 耦合表面节点转角应等于参考节点扭转角");
    STRUCT_CHECK(fabs(result.reaction_moments[0 * 3 + 0] + 1.0) < 1.0e-8,
                 "B32 固支端扭转反力矩应平衡外加力矩");
    STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 3, 1) <
                     1.0e-9,
                 "B32 转动耦合扭转结果应与直接端部力矩模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳单节点转动耦合与直接节点力矩等价。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,5,1.\n*END STEP\n",
             shell4_plain);
    status = run_structure_case("kin_s4_rot_direct.inp", text, &model, &spec,
                                &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n5,5,1.\n*END STEP\n",
             shell4_prefix);
    status = run_structure_case("kin_s4_rot_coupled.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 5);
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                      result.rotations[ref_node * 3 + 0]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 1] -
                          result.rotations[ref_node * 3 + 1]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 2] -
                          result.rotations[ref_node * 3 + 2]) < 1.0e-12,
                 "S4 壳表面节点三个转动自由度应等于参考节点转动");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "S4 壳转动耦合自由方程残差应接近零");
    STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 4, 1) <
                     1.0e-9,
                 "S4 转动耦合结果应与直接节点力矩模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 组合平移+转动耦合参考点偏移的载荷等效与位置项。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,3,2.\n2,5,-2.\n*END STEP\n",
             beam31_plain);
    status = run_structure_case("kin_b31_offset_direct.inp", text, &model,
                                &spec, &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*BOUNDARY\n1,1,6\n"
             "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n1,6\n"
             "*STEP\n*STATIC\n*CLOAD\n3,3,2.\n*END STEP\n");
    status = run_structure_case("kin_b31_offset_coupled.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 3);
    {
        double r[3] = {model.nodes[node2].xyz[0] -
                           model.nodes[ref_node].xyz[0],
                       model.nodes[node2].xyz[1] -
                           model.nodes[ref_node].xyz[1],
                       model.nodes[node2].xyz[2] -
                           model.nodes[ref_node].xyz[2]};
        double theta[3] = {result.rotations[ref_node * 3 + 0],
                           result.rotations[ref_node * 3 + 1],
                           result.rotations[ref_node * 3 + 2]};
        STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] - theta[0]) <
                         1.0e-12 &&
                         fabs(result.rotations[node2 * 3 + 1] - theta[1]) <
                             1.0e-12 &&
                         fabs(result.rotations[node2 * 3 + 2] - theta[2]) <
                             1.0e-12,
                     "组合耦合表面节点转动应等于参考节点转动");
        for (axis = 0; axis < 3; ++axis) {
            double cross[3];
            cross[0] = theta[1] * r[2] - theta[2] * r[1];
            cross[1] = theta[2] * r[0] - theta[0] * r[2];
            cross[2] = theta[0] * r[1] - theta[1] * r[0];
            STRUCT_CHECK(fabs(result.displacements[node2 * 3 + axis] -
                              (result.displacements[ref_node * 3 + axis] +
                               cross[axis])) < 1.0e-10,
                         "组合耦合位移应满足 u_node=u_ref+theta×r");
        }
        STRUCT_CHECK(fabs(r[0]) > 0.5 &&
                         fabs(result.rotations[ref_node * 3 + 1]) > 1.0 &&
                         fabs(result.displacements[ref_node * 3 + 2]) > 1.0,
                     "参考点偏移应通过位置项产生非零参考位移");
        STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 2,
                                                     1) < 1.0e-8,
                     "组合耦合结果应与参考点等效直接载荷模型一致");
        ccx_static_result_free(&result);
        ccx_static_result_free(&reference);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* S8R 壳转动耦合与直接节点力矩等价比较。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,5,1.\n*END STEP\n",
             shell8r_plain);
    status = run_structure_case("kin_s8r_rot_direct.inp", text, &model,
                                &spec, &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n9,5,1.\n*END STEP\n",
             shell8r_prefix);
    status = run_structure_case("kin_s8r_rot_coupled.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 9);
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                      result.rotations[ref_node * 3 + 0]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 1] -
                          result.rotations[ref_node * 3 + 1]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 2] -
                          result.rotations[ref_node * 3 + 2]) < 1.0e-12,
                 "S8R 壳表面节点三个转动自由度应等于参考节点转动");
    STRUCT_CHECK(result.max_free_residual < 1.0e-7,
                 "S8R 壳转动耦合自由方程残差应接近零");
    STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 8, 1) <
                     1.0e-8,
                 "S8R 转动耦合结果应与直接节点力矩模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 全节点刚体转动：参考点弹簧提供转动刚度，梁应零应变零内力。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,0,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SPRING,ELSET=ES\n5\n100.\n"
             "*SURFACE,TYPE=NODE,NAME=ALLB\n1\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=ALLB,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n1,6\n"
             "*BOUNDARY\n3,1,3\n3,4,4\n3,6,6\n"
             "*STEP\n*STATIC\n*CLOAD\n3,5,2.\n*END STEP\n");
    status = run_structure_case("kin_rigid_rotation.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 1);
    ref_node = ccx_model_find_node(&model, 2);
    {
        ccx_int n1 = ccx_model_find_node(&model, 1);
        ccx_int n2 = ccx_model_find_node(&model, 2);
        ccx_int n3 = ccx_model_find_node(&model, 3);
        double theta = 2.0 / 100.0;
        STRUCT_CHECK(result.free_dof_count == 1 &&
                         fabs(result.rotations[n1 * 3 + 1] - theta) <
                             1.0e-12 &&
                         fabs(result.rotations[n2 * 3 + 1] - theta) <
                             1.0e-12 &&
                         fabs(result.rotations[n3 * 3 + 1] - theta) <
                             1.0e-12,
                     "全节点转动耦合应使梁节点与参考节点转角等于 M/k");
        STRUCT_CHECK(fabs(result.displacements[n1 * 3 + 2] + theta) <
                         1.0e-12 &&
                         fabs(result.displacements[n2 * 3 + 2] + 2.0 * theta) <
                             1.0e-12 &&
                         fabs(result.displacements[n3 * 3 + 2]) < 1.0e-12,
                     "绕参考点刚体转动应满足 u=theta×r");
        STRUCT_CHECK(rigid_result_zero_stress(&model, &result),
                     "全节点绕参考点刚体转动应无应变和无内力");
        (void)node2;
        (void)ref_node;
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行全部阶段3结构单元和整体算例测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
/*
 * 检查 MASS 点质量单元的线性静力行为：弹簧-质量解析解、重力与离心载荷、
 * 二维/轴对称节点活动自由度、多点约束质量投影和无积分点结果布局。
 */
void test_mass_static_overall(void)
{
    static const char *const spring_gravity =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n100.\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,GRAV,10.,1.,0.,0.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const spring_centrifugal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n100.\n"
        "*MASS,ELSET=EM\n3.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,CENTRIF,5.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const plane_mass =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EC\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n1.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*NSET,NSET=LEFT\n1,4\n"
        "*BOUNDARY\nLEFT,1,2\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,GRAV,10.,0.,1.,0.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const plane_mass_cload =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EC\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n1.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*NSET,NSET=LEFT\n1,4\n"
        "*BOUNDARY\nLEFT,1,2\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const axisym_mass =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EC\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n"
        "*MASS,ELSET=EM\n4.\n"
        "*BOUNDARY\n1,1,2\n4,1,2\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const axisym_mass_cload =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EC\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n"
        "*MASS,ELSET=EM\n4.\n"
        "*BOUNDARY\n1,1,2\n4,1,2\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,24.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const equation_mass =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n3,2\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*MASS,ELSET=EM\n1.5\n"
        "*EQUATION\n2\n2,1,1.,1,1,-1.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,GRAV,10.,1.,0.,0.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult cload_result;
    CcxError error;
    unsigned char *active = NULL;
    double cload_displacements[32];
    double reaction_sum;
    int status;
    int i;

    /* 弹簧+质量重力：u=F/k，固定端反力平衡，MASS 无积分点。 */
    status = run_structure_case("mass_spring_gravity.inp", spring_gravity,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[1 * 3] - 0.2) < 1.0e-12,
                 "MASS 重力位移应为 m*g/k");
    STRUCT_CHECK(fabs(result.reactions[0] + 20.0) < 1.0e-10,
                 "MASS 重力固定端反力应平衡总载荷");
    STRUCT_CHECK(result.free_dof_count == 1,
                 "弹簧+MASS 模型应只有一个自由方程");
    STRUCT_CHECK(result.element_ip_count[1] == 0 &&
                     result.element_ip_offset[1] ==
                         result.element_ip_offset[0] &&
                     result.element_ip_offset[2] ==
                         result.element_ip_offset[1] &&
                     fabs(result.element_axial_force[1]) < 1.0e-30,
                 "MASS 单元不应产生积分点或内力结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 弹簧+质量离心：u=m*omega^2*r/k。 */
    status = run_structure_case("mass_spring_centrif.inp",
                                spring_centrifugal, &model, &spec, &result,
                                &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[1 * 3] - 0.3) < 1.0e-12,
                 "MASS 离心位移应为 m*omega^2*r/k");
    STRUCT_CHECK(fabs(result.reactions[0] + 30.0) < 1.0e-10,
                 "MASS 离心固定端反力应平衡总载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维实体节点上的 MASS 只激活面内平移自由度，重力与等效集中力一致。 */
    status = run_structure_case("mass_plane.inp", plane_mass, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 4,
                 "平面实体节点上的 MASS 不应增加面外自由度");
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(active[1 * 6] && active[1 * 6 + 1] &&
                     !active[1 * 6 + 2] && !active[1 * 6 + 3],
                 "平面节点 MASS 只应激活两个面内平移自由度");
    free(active);
    active = NULL;
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum + 10.0) < 1.0e-9,
                 "平面 MASS 重力总反力应为 -m*g");
    STRUCT_CHECK(fabs(result.displacements[1 * 3 + 2]) < 1.0e-30 &&
                     fabs(result.reactions[1 * 3 + 2]) < 1.0e-30,
                 "平面 MASS 重力不应产生面外位移或反力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("mass_plane_cload.inp", plane_mass_cload,
                                &model, &spec, &cload_result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        cload_displacements[i] = cload_result.displacements[i];
    }
    ccx_static_result_free(&cload_result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    /* 重新求解重力算例以逐节点比较位移。 */
    status = run_structure_case("mass_plane_compare.inp", plane_mass,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        STRUCT_CHECK(fabs(result.displacements[i] -
                          cload_displacements[i]) <
                         1.0e-12 * (1.0 + fabs(cload_displacements[i])),
                     "MASS 重力应与等效节点集中力位移一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 轴对称节点上的 MASS 离心载荷与等效径向集中力一致。 */
    status = run_structure_case("mass_axisym.inp", axisym_mass, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.displacements[1 * 3] > 0.0,
                 "轴对称 MASS 离心应产生正向径向位移");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("mass_axisym_cload.inp", axisym_mass_cload,
                                &model, &spec, &cload_result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        cload_displacements[i] = cload_result.displacements[i];
    }
    ccx_static_result_free(&cload_result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    status = run_structure_case("mass_axisym_compare.inp", axisym_mass,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        STRUCT_CHECK(fabs(result.displacements[i] -
                          cload_displacements[i]) <
                         1.0e-12 * (1.0 + fabs(cload_displacements[i])),
                     "MASS 离心应与等效径向集中力位移一致");
    }
    STRUCT_CHECK(fabs(result.displacements[1 * 3 + 2]) < 1.0e-30,
                 "轴对称 MASS 不应产生活动平面外的位移");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 轴对称 MASS 的离心轴必须平行全局 y 轴。 */
    {
        static const char *const wrong_axis =
            "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
            "*ELEMENT,TYPE=CAX4,ELSET=EC\n1,1,2,3,4\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
            "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n"
            "*MASS,ELSET=EM\n4.\n"
            "*BOUNDARY\n1,1,2\n4,1,2\n"
            "*STEP\n*STATIC\n*DLOAD\nEM,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
            "*END STEP\n";
        status = run_structure_case("mass_axisym_bad_axis.inp", wrong_axis,
                                    &model, &spec, &result, &error);
        STRUCT_CHECK(status != CCX_OK && strstr(error.message, "y 轴") != NULL,
                     "轴对称节点 MASS 离心轴不平行 y 轴时应拒绝");
        if (status == CCX_OK) {
            ccx_static_result_free(&result);
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* *EQUATION 连接的 MASS 质量与载荷参与 MPC 投影。 */
    status = run_structure_case("mass_equation.inp", equation_mass, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 1,
                 "MASS 与 *EQUATION 组合应只有一个自由方程");
    STRUCT_CHECK(fabs(result.displacements[0] - 0.3) < 1.0e-12 &&
                     fabs(result.displacements[1 * 3] - 0.3) < 1.0e-12,
                 "MPC 连接的 MASS 总质量与重力应投影到同一自由方程");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 几何非线性静力明确拒绝 MASS，不静默忽略点质量。 */
    {
        static const char *const nlgeom_mass =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
            "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
            "*SPRING,ELSET=ES\n100.\n"
            "*MASS,ELSET=EM\n2.\n"
            "*BOUNDARY\n1,1,6\n2,2,3\n"
            "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,10.\n*END STEP\n";
        status = run_structure_case("mass_nlgeom.inp", nlgeom_mass, &model,
                                    &spec, &result, &error);
        STRUCT_CHECK(status != CCX_OK &&
                         strstr(error.message, "MASS") != NULL,
                     "几何非线性静力应明确拒绝 MASS 点质量单元");
        if (status == CCX_OK) {
            ccx_static_result_free(&result);
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

