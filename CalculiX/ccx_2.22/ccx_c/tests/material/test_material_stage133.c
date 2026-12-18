#include "test_material_common.h"

/*
 * 阶段133 Mohr-Coulomb 弹塑性材料点、单立方体分析与拒绝边界测试。
 */
#define S133_MOHR_MATERIAL                                                   \
    "*MATERIAL,NAME=M\n*ELASTIC\n21000.,0.26\n"                              \
    "*MOHR COULOMB\n10.,10.\n"                                               \
    "*MOHR COULOMB HARDENING\n10.,0.\n100.,1.\n"

/*
 * 通过模型 API 建立 Mohr-Coulomb 材料。
 * model：输出模型；young、poisson：弹性常数；phi、psi：角度；
 * cohesion、ep：硬化曲线粘聚力与等效塑性应变数组；count：点数；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int s133_build_material(CcxModel *model, double young, double poisson,
                               double phi, double psi,
                               const double *cohesion, const double *ep,
                               int count, CcxError *error)
{
    int status;
    int i;

    ccx_model_init(model);
    status = ccx_model_add_material(model, "M", error);
    if (status == CCX_OK) {
        status = ccx_model_set_elastic(model, 0, young, poisson, error);
    }
    if (status == CCX_OK) {
        status = ccx_model_set_mohr_coulomb(model, 0, phi, psi, error);
    }
    for (i = 0; status == CCX_OK && i < count; ++i) {
        status = ccx_model_add_mohr_hardening_point(model, 0, cohesion[i],
                                                    ep[i], error);
    }
    return status;
}

/*
 * 检查材料点单剪弹性、Mohr-Coulomb 屈服、非关联流动、硬化插值与失败回滚。
 */
void test_stage133_mohr_material_point(void)
{
    const double zero_curve[2] = {0.0, 0.0};
    const double zero_curve_ep[2] = {0.0, 1.0};
    const double constant_curve[1] = {10.0};
    const double zero_ep[1] = {0.0};
    const double curve[3] = {10.0, 50.0, 100.0};
    const double curve_ep[3] = {0.0, 0.2, 1.0};
    CcxModel model;
    CcxModel psi_model;
    CcxModel fail_model;
    CcxMaterialHistory history;
    CcxMaterialHistory old_history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult psi_result;
    CcxError error;
    double strain[6] = {0.0, 0.0, 0.0, 0.0, 0.01, 0.0};
    double elastic_strain[6] = {0.0, 0.0, 0.0, 0.0, 5.0e-5, 0.0};
    double failure_strain[6] = {0.0060177551682380065, 0.0, 0.0, 0.0,
                                0.029470843559469312, 0.0};
    double expected_ep;
    double principal_max;
    double principal_min;
    double principal_a;
    double principal_b;
    double k;
    double cohesion;
    double slope;
    int status;
    int i;

    ccx_error_init(&error);
    MAT_REQUIRE(s133_build_material(&model, 210000.0, 0.0, 20.0, 0.0,
                                    zero_curve, zero_curve_ep, 2,
                                    &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    status = ccx_material_solid_update(&model.materials[0], strain,
                                       &history, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected_ep = sqrt(4.0 / 3.0) * 0.005;
    MAT_CHECK(result.plastic == 1 &&
                  fabs(result.history.equivalent_plastic_strain -
                       expected_ep) < 1.0e-10 &&
                  fabs(result.history.mohr_previous_equivalent_plastic_strain) <
                      1.0e-14,
              "官方单剪算例应给出 PE=sqrt(4/3)*0.005 且记录上次增量应变");
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(fabs(result.stress[i]) < 1.0e-9,
                  "零粘聚力单剪完全屈服后应力应为零");
        MAT_CHECK(result.history.plastic_strain[i] == 0.0,
                  "Mohr-Coulomb 历史塑性应变张量按旧程序保持初值");
        MAT_CHECK(history.plastic_strain[i] == 0.0 &&
                      history.equivalent_plastic_strain == 0.0,
                  "材料更新不得修改已提交旧历史");
    }
    ccx_model_free(&model);

    /* 非零粘聚力小剪应变应为弹性，切线等于各向同性弹性矩阵。 */
    ccx_error_init(&error);
    MAT_REQUIRE(s133_build_material(&model, 210000.0, 0.0, 20.0, 0.0,
                                    constant_curve, zero_ep, 1,
                                    &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    status = ccx_material_solid_update(&model.materials[0], elastic_strain,
                                       &history, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[4] - 5.25) < 1.0e-10 &&
                  result.history.equivalent_plastic_strain == 0.0,
              "粘聚力 10 的小剪应变应保持弹性并给出剪应力 5.25");
    MAT_CHECK(fabs(result.tangent[0] - 210000.0) < 1.0e-8 &&
                  fabs(result.tangent[7] - 210000.0) < 1.0e-8 &&
                  fabs(result.tangent[14] - 210000.0) < 1.0e-8 &&
                  fabs(result.tangent[21] - 105000.0) < 1.0e-8 &&
                  fabs(result.tangent[28] - 105000.0) < 1.0e-8 &&
                  fabs(result.tangent[35] - 105000.0) < 1.0e-8,
              "弹性分支切线应为各向同性弹性刚度");
    ccx_model_free(&model);

    /* 剪胀角 psi=10 改变流动方向 m，验证非关联流动公式。 */
    ccx_error_init(&error);
    MAT_REQUIRE(s133_build_material(&psi_model, 210000.0, 0.0, 20.0, 10.0,
                                    zero_curve, zero_curve_ep, 2,
                                    &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    status = ccx_material_solid_update(&psi_model.materials[0], strain,
                                       &history, &psi_result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    k = (1.0 + sin(20.0 * 4.0 * atan(1.0) / 180.0)) /
        (1.0 - sin(20.0 * 4.0 * atan(1.0) / 180.0));
    principal_a = psi_result.stress[0] + psi_result.stress[4];
    principal_b = psi_result.stress[0] - psi_result.stress[4];
    principal_max = fmax(fmax(principal_a, principal_b),
                         psi_result.stress[1]);
    principal_min = fmin(fmin(principal_a, principal_b),
                         psi_result.stress[1]);
    MAT_CHECK(psi_result.plastic == 1 &&
                  fabs(psi_result.history.equivalent_plastic_strain -
                       expected_ep) > 1.0e-5,
              "剪胀角 psi=10 应通过流动方向 m 改变等效塑性应变");
    MAT_CHECK(fabs(k * principal_max - principal_min) < 1.0e-6 &&
                  fabs(psi_result.stress[0] - psi_result.stress[2]) <
                      1.0e-8 &&
                  fabs(psi_result.stress[1]) > 10.0 &&
                  fabs(psi_result.stress[4]) > 10.0,
              "非关联流动结果应满足 Mohr-Coulomb 屈服面并出现法向应力");
    ccx_model_free(&psi_model);

    /* 硬化曲线线性插值、端点常值与斜率。 */
    ccx_error_init(&error);
    MAT_REQUIRE(s133_build_material(&model, 21000.0, 0.26, 10.0, 10.0,
                                    curve, curve_ep, 3, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_material_mohr_cohesion(&model.materials[0], 0.1,
                                           &cohesion, &slope,
                                           &error) == CCX_OK,
                error.message);
    MAT_CHECK(fabs(cohesion - 30.0) < 1.0e-10 &&
                  fabs(slope - 200.0) < 1.0e-10,
              "硬化曲线 0.1 处应线性插值 c=30、斜率 200");
    MAT_REQUIRE(ccx_material_mohr_cohesion(&model.materials[0], 0.2,
                                           &cohesion, &slope,
                                           &error) == CCX_OK,
                error.message);
    MAT_CHECK(fabs(cohesion - 50.0) < 1.0e-10 &&
                  fabs(slope - 62.5) < 1.0e-10,
              "硬化曲线节点 0.2 处应取第二段斜率");
    MAT_REQUIRE(ccx_material_mohr_cohesion(&model.materials[0], 2.0,
                                           &cohesion, &slope,
                                           &error) == CCX_OK,
                error.message);
    MAT_CHECK(fabs(cohesion - 100.0) < 1.0e-10 && slope == 0.0,
              "超过末点后粘聚力取端点常值且斜率为零");
    MAT_REQUIRE(ccx_material_mohr_cohesion(&model.materials[0], -0.1,
                                           &cohesion, &slope,
                                           &error) == CCX_OK,
                error.message);
    MAT_CHECK(fabs(cohesion - 10.0) < 1.0e-10 && slope == 0.0,
              "低于首点粘聚力取首点常值且斜率为零");
    ccx_model_free(&model);

    /* 返回映射失败应保持 result 不变，且旧历史不被污染。 */
    ccx_error_init(&error);
    MAT_REQUIRE(s133_build_material(&fail_model, 21000.0, 0.26, 10.0, 10.0,
                                    curve, curve_ep, 3, &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&old_history);
    old_history.equivalent_plastic_strain = 0.0013534928777980855;
    history = old_history;
    memset(&result, 0, sizeof(result));
    result.stress[0] = 777.0;
    status = ccx_material_solid_update(&fail_model.materials[0],
                                       failure_strain, &old_history,
                                       &result, &error);
    MAT_CHECK(status != CCX_OK && result.stress[0] == 777.0 &&
                  memcmp(&old_history, &history, sizeof(history)) == 0,
              "返回映射失败应报错且不修改结果或已提交历史");
    ccx_model_free(&fail_model);
}

/*
 * 检查单 C3D8 立方体 Mohr-Coulomb 静力求解、反力平衡、PEEQ 与 FRD 输出。
 */
void test_stage133_mohr_cube(void)
{
    static const char *const cube_input =
        "*NODE,NSET=NALL\n"
        "1,1,1,0\n2,1,0,0\n3,1,0,1\n4,1,1,1\n"
        "5,0,1,0\n6,0,0,0\n7,0,0,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=DOWN\n1,2,5,6\n"
        "*NSET,NSET=UP\n3,4,7,8\n"
        S133_MOHR_MATERIAL
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*STEP,INC=1000\n*STATIC\n1.e-3,1.\n"
        "*BOUNDARY\nDOWN,1,3,0.\nUP,2,3,0.\n"
        "*CLOAD\n3,1,10.\n4,1,10.\n7,1,10.\n8,1,10.\n"
        "*NODE FILE,FREQUENCY=100\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*EL FILE,FREQUENCY=100\nS,PEEQ,NOE\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[1024];
    char path[1200];
    double pe_values[8];
    double reaction_sum = 0.0;
    static const int fixed_nodes[4] = {0, 1, 4, 5};
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_mat_case("stage133_cube.inp", cube_input, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6 &&
                  result.increment_count >= 20,
              "Mohr-Coulomb 立方体应标记材料非线性并收敛到足够增量数");
    MAT_CHECK(fabs(result.displacements[2 * 3] - 4.20660e-2) < 1.0e-6 &&
                  fabs(result.displacements[3 * 3] - 4.20660e-2) < 1.0e-6 &&
                  fabs(result.displacements[6 * 3] - 3.37913e-2) < 1.0e-6 &&
                  fabs(result.displacements[7 * 3] - 3.37913e-2) < 1.0e-6,
              "单剪加载顶层位移应与官方参考一致");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 40.0) < 1.0e-4,
              "固定面 x 向反力总和应平衡 40 的剪力载荷");
    MAT_CHECK(result.element_ip_count[0] == 8,
              "C3D8 立方体应有 8 个积分点");
    for (i = 0; i < 8; ++i) {
        MAT_CHECK(result.element_equivalent_plastic_strain[i] > 0.05 &&
                      isfinite(result.element_stress[i * 6]) &&
                      fabs(result.element_plastic_strain[i * 6]) < 1.0e-12,
                  "积分点应产生 Mohr-Coulomb 塑性应变且应力有限");
    }
    snprintf(base, sizeof(base), "%s/stage133_cube", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  PE"),
              "FRD 应包含 DISP、STRESS 与 PE 块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, pe_values),
                "FRD 应可读取 PE 标量块");
    for (i = 0; i < 8; ++i) {
        MAT_CHECK(fabs(pe_values[i] -
                       result.nodal_equivalent_plastic_strain[i]) < 1.0e-5 &&
                      pe_values[i] > 0.05,
                  "FRD PE 节点值应与节点平均 PEEQ 一致且非零");
    }
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "equivalent plastic strain"),
              "DAT 应输出 *EL PRINT PEEQ 等效塑性应变块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* C3D8R 减缩积分三维实体应支持 Mohr-Coulomb 材料非线性路径。 */
    {
        char reduced_text[4096];
        const char *type_position = strstr(cube_input, "C3D8,");

        MAT_REQUIRE(type_position != NULL, "应能找到 C3D8 单元类型文本");
        snprintf(reduced_text, sizeof(reduced_text), "%.*sC3D8R,%s",
                 (int)(type_position - cube_input), cube_input,
                 type_position + 5);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_mat_case("stage133_cube_reduced.inp", reduced_text,
                                &model, &spec, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        int reduced_ip_count = result.element_ip_count[0];
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.increment_count > 0 &&
                      reduced_ip_count == 1,
                  "C3D8R Mohr-Coulomb 应求解成功且为单积分点");
        for (i = 0; i < reduced_ip_count; ++i) {
            MAT_CHECK(result.element_equivalent_plastic_strain[i] > 0.05 &&
                          isfinite(result.element_stress[i * 6]),
                      "C3D8R 每个积分点应产生有限应力与塑性应变");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查 Mohr-Coulomb 与 NLGEOM、二维、壳、接触/绑定、温度、动力/模态、
 * 缺硬化曲线及非法参数的明确拒绝。
 */
void test_stage133_mohr_rejections(void)
{
    static const char *const shell_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        S133_MOHR_MATERIAL
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const dynamic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        S133_MOHR_MATERIAL
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*STEP\n*DYNAMIC\n0.01,1.\n*END STEP\n";
    static const char *const frequency_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        S133_MOHR_MATERIAL
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*STEP\n*FREQUENCY\n2\n*END STEP\n";
    static const char *const contact_input =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
        "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
        "*NSET,NSET=NSLAV\n9,10,11,12\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        S133_MOHR_MATERIAL
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const tie_input =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
        "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
        "*NSET,NSET=NSLAV\n9,10,11,12\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        S133_MOHR_MATERIAL
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    CcxError error;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), S133_MOHR_MATERIAL, "",
                                ",NLGEOM", "0.05,1.,1e-6,0.05", "", 10.0),
                "构造 Mohr-Coulomb NLGEOM 输入失败");
    expect_parse_error("stage133_nlgeom.inp", text, "Mohr-Coulomb",
                       "Mohr-Coulomb 与 NLGEOM 组合应明确报错");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), S133_MOHR_MATERIAL, "",
                                "", "0.05,1.,1e-6,0.05", "", 10.0),
                "构造 Mohr-Coulomb 温度输入失败");
    MAT_REQUIRE(insert_cube_step_block(text, sizeof(text),
                                       "*TEMPERATURE\nNALL,100.\n"),
                "插入 *TEMPERATURE 失败");
    expect_parse_error("stage133_temp.inp", text, "温度",
                       "Mohr-Coulomb 与温度载荷组合应明确报错");
    MAT_REQUIRE(build_2d_type_case(text, sizeof(text), "CPE4",
                                   S133_MOHR_MATERIAL, ""),
                "构造二维 Mohr-Coulomb 输入失败");
    expect_parse_error("stage133_2d.inp", text, "三维实体",
                       "Mohr-Coulomb 与二维实体组合应明确报错");
    expect_parse_error("stage133_shell.inp", shell_input, "三维实体",
                       "Mohr-Coulomb 与壳单元组合应明确报错");
    expect_parse_error("stage133_contact.inp", contact_input, "接触",
                       "Mohr-Coulomb 与接触组合应明确报错");
    expect_parse_error("stage133_tie.inp", tie_input, "绑定",
                       "Mohr-Coulomb 与绑定组合应明确报错");
    expect_parse_error("stage133_dynamic.inp", dynamic_input, "Mohr-Coulomb",
                       "Mohr-Coulomb 与动力分析组合应明确报错");
    expect_parse_error("stage133_frequency.inp", frequency_input,
                       "Mohr-Coulomb",
                       "Mohr-Coulomb 与模态/频率分析组合应明确报错");
    MAT_REQUIRE(build_cube_case(
                    text, sizeof(text),
                    "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
                    "*MOHR COULOMB\n20.,0.\n",
                    "", "", "0.05,1.,1e-6,0.05", "", 10.0),
                "构造缺硬化曲线输入失败");
    expect_parse_error("stage133_no_hardening.inp", text,
                       "缺少 *MOHR COULOMB HARDENING",
                       "Mohr-Coulomb 缺少硬化曲线应明确报错");
    MAT_REQUIRE(build_cube_case(
                    text, sizeof(text),
                    "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
                    "*MOHR COULOMB\n0.,0.\n"
                    "*MOHR COULOMB HARDENING\n0.,0.\n",
                    "", "", "0.05,1.,1e-6,0.05", "", 10.0),
                "构造非法角度输入失败");
    expect_parse_error("stage133_bad_phi.inp", text, "内摩擦角",
                       "Mohr-Coulomb 非法内摩擦角应明确报错");
    ccx_error_init(&error);
    (void)error;
}
