#include "test_structures_common.h"

/*
 * 检查刚性体与桁架、实体、温度载荷、*EQUATION 链和错误组合的整体行为。
 */
void test_rigid_body_overall(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;
    int axis;
    const char *end_step = "*END STEP\n";

    /* 两根竖向桁架：ROT NODE 广义力矩解析解。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "", "", "", "",
                       "*CLOAD\n6,2,1.\n"),
                   "构造刚性体双桁架力矩输入失败");
    status = run_structure_case("rb_two_bar_moment.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int ref = ccx_model_find_node(&model, 5);
        ccx_int rot = ccx_model_find_node(&model, 6);
        double q = result.displacements[rot * 3 + 1];
        double u_ref[3];
        double theta[3];
        double r_data[2][3] = {{-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}};
        double my = 0.0;
        double force_sum = 0.0;

        STRUCT_CHECK(result.free_dof_count == 2,
                     "双桁架刚性体模型应只有 REF_z 与 ROT_y 两个自由方程");
        STRUCT_CHECK(fabs(q - 0.005) < 1.0e-12,
                     "ROT NODE y 广义转动应等于 2*M/(k*a^2)");
        STRUCT_CHECK(fabs(result.displacements[2 * 3 + 2] - 0.005) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 2] + 0.005) <
                             1.0e-12,
                     "刚性体端节点 z 位移应符合绕 REF 中心的小转动场");
        STRUCT_CHECK(fabs(result.displacements[2 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.displacements[2 * 3 + 1]) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 1]) < 1.0e-12,
                     "绕 y 轴小转动不产生端节点 x、y 平移");
        STRUCT_CHECK(fabs(result.displacements[ref * 3 + 2]) < 1.0e-12,
                     "纯力矩下 REF 节点平移应为零");
        for (axis = 0; axis < 3; ++axis) {
            u_ref[axis] = result.displacements[ref * 3 + axis];
            theta[axis] = result.displacements[rot * 3 + axis];
        }
        for (i = 0; i < 2; ++i) {
            int node_index = i == 0 ? 2 : 3;
            double expected[3];
            expected[0] = u_ref[0] + theta[1] * r_data[i][2] -
                          theta[2] * r_data[i][1];
            expected[1] = u_ref[1] + theta[2] * r_data[i][0] -
                          theta[0] * r_data[i][2];
            expected[2] = u_ref[2] + theta[0] * r_data[i][1] -
                          theta[1] * r_data[i][0];
            STRUCT_CHECK(fabs(result.displacements[node_index * 3 + 0] -
                              expected[0]) < 1.0e-12 &&
                             fabs(result.displacements[node_index * 3 + 1] -
                                  expected[1]) < 1.0e-12 &&
                             fabs(result.displacements[node_index * 3 + 2] -
                                  expected[2]) < 1.0e-12,
                         "刚性体从节点位移应精确满足 u=u_ref+theta×r");
        }
        for (i = 0; i < 2; ++i) {
            double x = model.nodes[i].xyz[0];
            double z = model.nodes[i].xyz[2];
            double fx = result.reactions[i * 3 + 0];
            double fz = result.reactions[i * 3 + 2];
            my += z * fx - x * fz;
        }
        for (i = 0; i < 4; ++i) {
            force_sum += result.reactions[i * 3 + 0] +
                         result.reactions[i * 3 + 1] +
                         result.reactions[i * 3 + 2];
        }
        STRUCT_CHECK(fabs(my + 1.0) < 1.0e-10,
                     "固定端反力矩应平衡 ROT NODE 的广义力矩");
        STRUCT_CHECK(fabs(force_sum) < 1.0e-10,
                     "全部结构节点反力合力应为零");
        STRUCT_CHECK(fabs(result.reactions[rot * 3 + 1] + 1.0) < 1.0e-10,
                     "ROT NODE 广义自由度反力应等于外加力矩的负值");
        STRUCT_CHECK(fabs(result.reactions[2 * 3 + 2] - 0.5) < 1.0e-10 &&
                         fabs(result.reactions[3 * 3 + 2] + 0.5) < 1.0e-10,
                     "刚性体从节点反力应等于杆端约束力");
        STRUCT_CHECK(result.max_free_residual < 1.0e-10,
                     "刚性体力矩算例自由方程残差过大");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两根竖向桁架：REF NODE 集中力解析解。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "", "", "", "",
                       "*CLOAD\n5,3,2.\n"),
                   "构造刚性体双桁架集中力输入失败");
    status = run_structure_case("rb_two_bar_force.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int rot = ccx_model_find_node(&model, 6);
        double ground_fz = result.reactions[0 * 3 + 2] +
                           result.reactions[1 * 3 + 2];
        STRUCT_CHECK(fabs(result.displacements[2 * 3 + 2] - 0.01) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 2] - 0.01) <
                             1.0e-12,
                     "REF 节点竖向集中力应使两端节点产生 P/(2*k) 平移");
        STRUCT_CHECK(fabs(result.displacements[rot * 3 + 1]) < 1.0e-12,
                     "对称平移载荷下 ROT NODE 广义转动应为零");
        STRUCT_CHECK(fabs(ground_fz + 2.0) < 1.0e-10,
                     "固定端总反力应平衡 REF NODE 集中力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两根竖向桁架：温度载荷与刚性体组合。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "*EXPANSION\n1.e-5\n", "", "", "",
                       ""),
                   "构造刚性体双桁架温度输入失败");
    /* 在分析步内追加温度载荷。 */
    {
        size_t used = strlen(text);
        char *end_marker;

        end_marker = strstr(text, "*END STEP");
        STRUCT_REQUIRE(end_marker != NULL, "缺少分析步结束标记");
        *end_marker = '\0';
        used = strlen(text);
        STRUCT_REQUIRE(struct_append(text, sizeof(text), &used,
                                     "*TEMPERATURE\nALLN,100.\n"
                                     "*END STEP\n"),
                       "追加刚性体温度载荷失败");
    }
    status = run_structure_case("rb_two_bar_thermal.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        STRUCT_CHECK(fabs(result.displacements[2 * 3 + 2] - 0.001) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 2] - 0.001) <
                             1.0e-12,
                     "刚性体两端节点自由热膨胀应为 alpha*dT*L");
        STRUCT_CHECK(fabs(result.displacements[4 * 3 + 2] - 0.001) < 1.0e-12,
                     "REF 节点应随刚性体自由热膨胀平移");
        STRUCT_CHECK(fabs(result.element_stress[0]) < 1.0e-10 &&
                         fabs(result.element_stress[1]) < 1.0e-10,
                     "刚性体自由热膨胀杆应力应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* *EQUATION 链式依赖：附加节点依赖刚性体从节点。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "", "",
                       "*EQUATION\n2\n7,3,1.,3,3,-1.\n", "",
                       "*CLOAD\n6,2,1.\n"),
                   "构造刚性体链式方程输入失败");
    status = run_structure_case("rb_equation_chain.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int node7 = ccx_model_find_node(&model, 7);
        STRUCT_CHECK(node7 != CCX_INDEX_NONE &&
                         fabs(result.displacements[node7 * 3 + 2] -
                              result.displacements[2 * 3 + 2]) < 1.0e-12,
                     "链式 *EQUATION 应从刚性体从节点位移正确展开");
        STRUCT_CHECK(result.free_dof_count == 2,
                     "链式方程不应增加自由方程数");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 非零指定位移与刚性体按既有规则拒绝。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "",
                       "*BOUNDARY\n5,3,3,0.01\n", "", "",
                       "*CLOAD\n6,2,1.\n"),
                   "构造非零边界组合输入失败");
    status = run_structure_case("rb_nonzero_boundary.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "非零指定位移") !=
                                         NULL,
                 "刚性体与非零指定位移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 刚性体之后追加的同依赖自由度 *EQUATION 应在求解前明确报错。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "", "",
                       "*EQUATION\n2\n3,3,1.,5,3,-1.\n", "",
                       "*CLOAD\n6,2,1.\n"),
                   "构造刚性体后方程冲突输入失败");
    status = run_structure_case("rb_equation_after.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "依赖自由度") !=
                                         NULL,
                 "刚性体后的重复依赖自由度应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* C3D8 立方体：顶面刚性体承受绕 y 轴力矩。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*NSET,NSET=BOT\n1,2,3,4\n*BOUNDARY\nBOT,1,3\n",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n",
                       "*STEP\n*STATIC\n*CLOAD\n10,2,1.\n", end_step),
                   "构造立方体刚性体力矩输入失败");
    status = run_structure_case("rb_cube_moment.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int ref = ccx_model_find_node(&model, 9);
        ccx_int rot = ccx_model_find_node(&model, 10);
        double u_ref[3];
        double theta[3];
        double my = 0.0;
        double fy = 0.0;
        double fz = 0.0;

        STRUCT_CHECK(result.free_dof_count == 6,
                     "立方体刚性体顶面应保留 6 个刚性主自由度");
        for (axis = 0; axis < 3; ++axis) {
            u_ref[axis] = result.displacements[ref * 3 + axis];
            theta[axis] = result.displacements[rot * 3 + axis];
        }
        STRUCT_CHECK(fabs(theta[1]) > 1.0e-6,
                     "绕 y 轴力矩应产生非零 y 向小转动");
        for (i = 5; i <= 8; ++i) {
            ccx_int node = ccx_model_find_node(&model, i);
            double r[3];
            double expected[3];
            for (axis = 0; axis < 3; ++axis) {
                r[axis] = model.nodes[node].xyz[axis] -
                          model.nodes[ref].xyz[axis];
            }
            expected[0] = u_ref[0] + theta[1] * r[2] -
                          theta[2] * r[1];
            expected[1] = u_ref[1] + theta[2] * r[0] -
                          theta[0] * r[2];
            expected[2] = u_ref[2] + theta[0] * r[1] -
                          theta[1] * r[0];
            STRUCT_CHECK(fabs(result.displacements[node * 3 + 0] -
                              expected[0]) < 1.0e-12 &&
                             fabs(result.displacements[node * 3 + 1] -
                                  expected[1]) < 1.0e-12 &&
                             fabs(result.displacements[node * 3 + 2] -
                                  expected[2]) < 1.0e-12,
                         "立方体顶面节点应满足刚性小转动位移场");
        }
        for (i = 1; i <= 4; ++i) {
            ccx_int node = ccx_model_find_node(&model, i);
            double x = model.nodes[node].xyz[0];
            double z = model.nodes[node].xyz[2];
            double fx = result.reactions[node * 3 + 0];
            double fzv = result.reactions[node * 3 + 2];
            my += z * fx - x * fzv;
            fy += result.reactions[node * 3 + 1];
            fz += fzv;
        }
        STRUCT_CHECK(fabs(my + 1.0) < 1.0e-9,
                     "立方体固定底面反力矩应平衡顶面刚性体力矩");
        STRUCT_CHECK(fabs(fy) < 1.0e-9 && fabs(fz) < 1.0e-9,
                     "立方体固定底面反力合力应为零");
        STRUCT_CHECK(fabs(result.reactions[rot * 3 + 1] + 1.0) < 1.0e-9,
                     "立方体 ROT NODE 广义反力应等于外加力矩负值");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* C3D8 立方体：重力体力与顶面刚性体组合。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "*DENSITY\n1.\n",
                       "*NSET,NSET=BOT\n1,2,3,4\n*BOUNDARY\nBOT,1,3\n",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n",
                       "*STEP\n*STATIC\n*DLOAD\n"
                       "EALL,GRAV,9.81,0.,0.,-1.\n", end_step),
                   "构造立方体刚性体重力输入失败");
    status = run_structure_case("rb_cube_gravity.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int ref = ccx_model_find_node(&model, 9);
        ccx_int rot = ccx_model_find_node(&model, 10);
        double u_ref[3];
        double theta[3];
        double fz = 0.0;

        for (axis = 0; axis < 3; ++axis) {
            u_ref[axis] = result.displacements[ref * 3 + axis];
            theta[axis] = result.displacements[rot * 3 + axis];
        }
        for (i = 1; i <= 4; ++i) {
            ccx_int node = ccx_model_find_node(&model, i);
            fz += result.reactions[node * 3 + 2];
        }
        STRUCT_CHECK(fabs(fz - 9.81) < 1.0e-8,
                     "固定底面竖向反力总和应等于立方体重量");
        for (i = 5; i <= 8; ++i) {
            ccx_int node = ccx_model_find_node(&model, i);
            double r[3];
            double expected[3];
            for (axis = 0; axis < 3; ++axis) {
                r[axis] = model.nodes[node].xyz[axis] -
                          model.nodes[ref].xyz[axis];
            }
            expected[0] = u_ref[0] + theta[1] * r[2] -
                          theta[2] * r[1];
            expected[1] = u_ref[1] + theta[2] * r[0] -
                          theta[0] * r[2];
            expected[2] = u_ref[2] + theta[0] * r[1] -
                          theta[1] * r[0];
            STRUCT_CHECK(fabs(result.displacements[node * 3 + 0] -
                              expected[0]) < 1.0e-12 &&
                             fabs(result.displacements[node * 3 + 1] -
                                  expected[1]) < 1.0e-12 &&
                             fabs(result.displacements[node * 3 + 2] -
                                  expected[2]) < 1.0e-12,
                         "重力作用下顶面节点仍应满足刚性体位移关系");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查梁/壳节点刚性体的静力解析行为：梁端部解析位移/转角/反力/力矩、
 * 纯刚体转动零应变/零内力、壳膜解析、混合实体+梁刚体纯转动。
 */
void test_rigid_body_rotational_overall(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    ccx_int node1;
    ccx_int node2;
    ccx_int node3;
    ccx_int ref;
    ccx_int rot;

    /* B31 悬臂端部刚性体 + REF 集中力 + ROT 广义力矩解析解。 */
    snprintf(text, sizeof(text),
             "*NODE\n"
             "1,0,0,0\n2,0,0,1\n3,0,0,1\n4,10,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*NSET,NSET=TIP\n2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.05\n1.,0.,0.\n"
             "*BOUNDARY\n1,1,6\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*STEP\n*STATIC\n*CLOAD\n3,1,1.\n4,2,0.5\n*END STEP\n");
    status = run_structure_case("rb_b31_bend.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node2 = ccx_model_find_node(&model, 2);
    ref = ccx_model_find_node(&model, 3);
    rot = ccx_model_find_node(&model, 4);
    {
        double inertia = 0.05 * 0.1 * 0.1 * 0.1 / 12.0;
        double shear_modulus = 1000.0 / (2.0 * 1.3);
        double shear_area = (5.0 / 6.0) * 0.1 * 0.05;
        double length = 1.0;
        double force = 1.0;
        double moment = 0.5;
        double expected_u = force * length * length * length /
                                (3.0 * 1000.0 * inertia) +
                            force * length / (shear_modulus * shear_area) +
                            moment * length * length /
                                (2.0 * 1000.0 * inertia);
        double expected_theta = force * length * length /
                                    (2.0 * 1000.0 * inertia) +
                                moment * length / (1000.0 * inertia);

        STRUCT_CHECK(fabs(result.displacements[node2 * 3 + 0] - expected_u) <
                         1.0e-8 * expected_u,
                     "梁端刚性体位移应等于 Timoshenko 梁端部位移解析解");
        STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 1] - expected_theta) <
                         1.0e-8 * expected_theta,
                     "梁端刚性体转角应等于梁端部转角解析解");
        STRUCT_CHECK(fabs(result.displacements[ref * 3 + 0] - expected_u) <
                         1.0e-8 * expected_u &&
                         fabs(result.displacements[rot * 3 + 1] -
                              expected_theta) <
                             1.0e-8 * expected_theta,
                     "REF 平移与 ROT 广义转角应分别等于梁端部位移和转角");
        STRUCT_CHECK(fabs(result.reactions[node1 * 3 + 0] + force) < 1.0e-8 &&
                         fabs(result.reaction_moments[node1 * 3 + 1] +
                              (length * force + moment)) < 1.0e-8,
                     "梁端刚性体固定端反力和反力矩应平衡外载");
        STRUCT_CHECK(fabs(result.displacements[rot * 3 + 0]) < 1.0e-10 &&
                         fabs(result.displacements[rot * 3 + 2]) < 1.0e-10,
                     "仅施加绕 y 弯矩时其余广义转角应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B32 悬臂端部节点刚性体应给出与直接端载一致的弯曲位移。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,0,0,1\n3,0,0,2\n4,0,0,2\n5,10,20,30\n"
             "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
             "*NSET,NSET=TIP\n3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.2\n1.,0.,0.\n"
             "*BOUNDARY\n1,1,6\n"
             "*RIGID BODY,NSET=TIP,REF NODE=4,ROT NODE=5\n"
             "*STEP\n*STATIC\n*CLOAD\n4,1,1.\n*END STEP\n");
    status = run_structure_case("rb_b32_bend.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node3 = ccx_model_find_node(&model, 3);
    ref = ccx_model_find_node(&model, 4);
    {
        double expected = 8.0 /
                          (3.0 * 210000.0 * (0.2 * 0.1 * 0.1 * 0.1 / 12.0));

        STRUCT_CHECK(fabs(result.displacements[node3 * 3 + 0] - expected) <
                         0.01 * expected &&
                         fabs(result.displacements[ref * 3 + 0] - expected) <
                         0.01 * expected,
                     "B32 端部刚性体位移应接近 Euler 梁解析解");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 纯刚体转动：梁全部节点从属刚性体，弹簧提供转动刚度，零应变零内力。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,1,0,0\n2,2,0,0\n3,0,0,0\n4,0,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,4\n"
             "*NSET,NSET=TIP\n1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SPRING,ELSET=ES\n3\n100.\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*BOUNDARY\n3,1,3\n4,1,2\n"
             "*STEP\n*STATIC\n*CLOAD\n4,3,2.\n*END STEP\n");
    status = run_structure_case("rb_b31_rigid_rotation.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node2 = ccx_model_find_node(&model, 2);
    ref = ccx_model_find_node(&model, 3);
    rot = ccx_model_find_node(&model, 4);
    {
        double q = 2.0 / 100.0;

        STRUCT_CHECK(fabs(result.displacements[node1 * 3 + 1] - q) < 1.0e-12 &&
                         fabs(result.displacements[node2 * 3 + 1] -
                              2.0 * q) < 1.0e-12,
                     "梁纯刚体转动节点位移应等于 q×r");
        STRUCT_CHECK(fabs(result.rotations[node1 * 3 + 2] - q) < 1.0e-12 &&
                         fabs(result.rotations[node2 * 3 + 2] - q) < 1.0e-12,
                     "梁纯刚体转动节点转角应等于广义转角 q");
        STRUCT_CHECK(fabs(result.displacements[rot * 3 + 2] - q) < 1.0e-12 &&
                         rigid_result_zero_stress(&model, &result),
                     "梁纯刚体转动应无应变和无内力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳膜解析：左边界固定，右边界刚性体平动，σyy=νσxx。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,1,0.5,0\n6,10,10,10\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*NSET,NSET=RIGHT\n2,3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\n1,1,6\n4,1,6\n5,2,3\n6,1,3\n"
             "*RIGID BODY,NSET=RIGHT,REF NODE=5,ROT NODE=6\n"
             "*STEP\n*STATIC\n*CLOAD\n5,1,1.\n*END STEP\n");
    status = run_structure_case("rb_s4_membrane.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    node3 = ccx_model_find_node(&model, 3);
    ref = ccx_model_find_node(&model, 5);
    rot = ccx_model_find_node(&model, 6);
    {
        double expected = (1.0 - 0.09) / (1000.0 * 0.1);
        double reaction_sum = 0.0;
        ccx_int left1 = ccx_model_find_node(&model, 1);
        ccx_int left4 = ccx_model_find_node(&model, 4);

        reaction_sum = result.reactions[left1 * 3 + 0] +
                       result.reactions[left4 * 3 + 0];
        STRUCT_CHECK(fabs(result.displacements[node2 * 3] - expected) <
                         1.0e-9 &&
                         fabs(result.displacements[node3 * 3] - expected) <
                         1.0e-9 &&
                         fabs(result.displacements[ref * 3] - expected) <
                         1.0e-9,
                     "S4 刚体边膜拉伸位移应为 FL(1-ν²)/(EtW)");
        STRUCT_CHECK(fabs(result.displacements[node2 * 3 + 1]) < 1.0e-12 &&
                         fabs(result.rotations[node2 * 3]) < 1.0e-12 &&
                         fabs(result.displacements[rot * 3]) < 1.0e-12,
                     "S4 刚体边应保持零横向位移和零广义转角");
        STRUCT_CHECK(fabs(reaction_sum + 1.0) < 1.0e-9,
                     "S4 壳固定边总反力应平衡外载");
        STRUCT_CHECK(fabs(result.nodal_stress[node2 * 6 + 0] - 10.0) < 1.0e-7 &&
                         fabs(result.nodal_stress[node2 * 6 + 1] - 3.0) <
                             1.0e-7,
                     "S4 壳膜应力应为 σxx=10、σyy=3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S8R 壳膜解析：右边界刚性体平动，解析应力与位移一致。 */
    snprintf(text, sizeof(text),
             "*NODE\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
             "9,1,0.5,0\n10,10,10,10\n"
             "*ELEMENT,TYPE=S8R,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
             "*NSET,NSET=RIGHT\n2,3,6\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\n1,1,6\n4,1,6\n8,1,6\n5,2,2\n7,2,2\n"
             "9,2,3\n10,1,3\n"
             "*RIGID BODY,NSET=RIGHT,REF NODE=9,ROT NODE=10\n"
             "*STEP\n*STATIC\n*CLOAD\n9,1,1.\n*END STEP\n");
    status = run_structure_case("rb_s8r_membrane.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    node3 = ccx_model_find_node(&model, 3);
    ref = ccx_model_find_node(&model, 9);
    {
        double expected = (1.0 - 0.09) / (1000.0 * 0.1);

        STRUCT_CHECK(fabs(result.displacements[node2 * 3] - expected) <
                         1.0e-9 &&
                         fabs(result.displacements[node3 * 3] - expected) <
                         1.0e-9 &&
                         fabs(result.displacements[ref * 3] - expected) <
                         1.0e-9,
                     "S8R 刚体边膜拉伸位移应为 FL(1-ν²)/(EtW)");
        STRUCT_CHECK(fabs(result.nodal_stress[node2 * 6 + 0] - 10.0) < 1.0e-7 &&
                         fabs(result.nodal_stress[node2 * 6 + 1] - 3.0) <
                             1.0e-7,
                     "S8R 壳膜应力应为 σxx=10、σyy=3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳纯刚体转动：全部节点从属刚性体，弹簧提供转动刚度。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
             "5,0,0,0\n6,0,0,0\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,6\n"
             "*NSET,NSET=ALLS\n1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*SPRING,ELSET=ES\n1\n50.\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*BOUNDARY\n5,1,3\n6,2,3\n"
             "*STEP\n*STATIC\n*CLOAD\n6,1,3.\n*END STEP\n");
    status = run_structure_case("rb_s4_rigid_rotation.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node3 = ccx_model_find_node(&model, 3);
    rot = ccx_model_find_node(&model, 6);
    {
        double q = 3.0 / 50.0;

        STRUCT_CHECK(fabs(result.displacements[node1 * 3 + 2]) < 1.0e-12 &&
                         fabs(result.displacements[node3 * 3 + 2] - q) <
                             1.0e-12,
                     "S4 纯刚体转动节点位移应等于 q×(x,y,0)");
        STRUCT_CHECK(fabs(result.rotations[node1 * 3] - q) < 1.0e-12 &&
                         fabs(result.rotations[node3 * 3] - q) < 1.0e-12,
                     "S4 纯刚体转动节点转角应等于广义转角 q");
        STRUCT_CHECK(fabs(result.displacements[rot * 3] - q) < 1.0e-12 &&
                         rigid_result_zero_stress(&model, &result),
                     "S4 纯刚体转动应无应变和无内力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 混合实体+梁 ELSET 纯刚体转动：实体节点与梁节点运动一致且零内力。 */
    snprintf(text, sizeof(text),
             "*NODE\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "9,2,0,0\n10,3,0,0\n11,0,0,0\n12,0,0,0\n"
             "*ELEMENT,TYPE=C3D8,ELSET=ESOL\n1,1,2,3,4,5,6,7,8\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n2,9,10\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n3,12\n"
             "*ELSET,ELSET=EMIX\n1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=ESOL,MATERIAL=EL\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SPRING,ELSET=ES\n3\n100.\n"
             "*RIGID BODY,ELSET=EMIX,REF NODE=11,ROT NODE=12\n"
             "*BOUNDARY\n11,1,3\n12,1,2\n"
             "*STEP\n*STATIC\n*CLOAD\n12,3,1.\n*END STEP\n");
    status = run_structure_case("rb_mixed_rigid_rotation.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node2 = ccx_model_find_node(&model, 2);
    node3 = ccx_model_find_node(&model, 3);
    {
        double q = 1.0 / 100.0;
        ccx_int beam_node = ccx_model_find_node(&model, 9);
        ccx_int node4 = ccx_model_find_node(&model, 4);

        STRUCT_CHECK(fabs(result.displacements[node1 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.displacements[node1 * 3 + 1]) < 1.0e-12 &&
                         fabs(result.displacements[node2 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.displacements[node2 * 3 + 1] - q) <
                             1.0e-12 &&
                         fabs(result.displacements[node3 * 3 + 0] + q) <
                             1.0e-12 &&
                         fabs(result.displacements[node3 * 3 + 1] - q) <
                             1.0e-12 &&
                         fabs(result.displacements[node4 * 3 + 0] + q) <
                             1.0e-12 &&
                         fabs(result.displacements[node4 * 3 + 1]) < 1.0e-12 &&
                         fabs(result.displacements[beam_node * 3 + 1] -
                              2.0 * q) < 1.0e-12,
                     "混合实体+梁刚体转动节点位移应等于 q×r");
        STRUCT_CHECK(fabs(result.rotations[node3 * 3 + 2]) < 1.0e-12 &&
                         fabs(result.rotations[beam_node * 3 + 2] - q) <
                             1.0e-12,
                     "混合模型实体无物理转角、梁节点转角应等于广义转角 q");
        STRUCT_CHECK(rigid_result_zero_stress(&model, &result),
                     "混合实体+梁纯刚体转动应无应变和无内力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

