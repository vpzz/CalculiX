#include "test_material_common.h"

/*
 * 测试二维蠕变固定增量时间传递、步长依赖与自适应分析步。
 * 对平面应变 CPE4 常轴力 m=0 蠕变分别用 4 和 8 个固定增量求解，确认 m=0
 * 时间硬化结果与步长无关并符合解析解；对平面应力 CPS4 的 n=2、m=1 蠕变
 * 分别用 4 和 8 个增量，确认各步均符合向后欧拉递推且粗步长蠕变更大；另以
 * 常数振幅的 CPE4 常轴力 *STATIC 自适应分析步检查多增量提交时间传递与最终
 * 载荷因子。检查增量数、历史记录数和最终总时间。
 */
void test_2d_creep_time_increments(void)
{
    static const char *const material_m0 =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n";
    static const char *const material_m1 =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n";
    static const char *const amplitude = "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error;
    double strain_error;
    double dt;
    double saved_ux[2];
    int increments[2] = {4, 8};
    int i;
    int status;

    for (i = 0; i < 2; ++i) {
        dt = 1.0 / (double)increments[i];
        MAT_REQUIRE(build_2d_type_creep_load_case(
                        text, sizeof(text), "CPS4", material_m0, 10.0,
                        increments[i], "", print_block_2d_default, ""),
                    "构造 m=0 不同增量 CPS4 蠕变输入失败");
        snprintf(name, sizeof(name), "mat_2d_creep_time_cps4_m0_%d.inp",
                 increments[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.increment_count == increments[i] &&
                      result.history_count == increments[i] &&
                      result.final_load_factor == 1.0 &&
                      result.history_times[result.history_count - 1] == 1.0,
                  "m=0 二维蠕变应完成指定固定增量并记录时间历史");
        creep_reference_state(1, 10.0, 1000.0, 0.3, 1.0e-3, 1.0, 0.0,
                              increments[i], dt, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5 &&
                      creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                  "m=0 二维蠕变结果应与增量划分无关并符合解析解");
        saved_ux[i] = result.displacements[3];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    MAT_CHECK(fabs(saved_ux[0] - saved_ux[1]) < 1.0e-8,
              "m=0 二维蠕变最终位移应与步长无关");

    for (i = 0; i < 2; ++i) {
        dt = 1.0 / (double)increments[i];
        MAT_REQUIRE(build_2d_type_creep_load_case(
                        text, sizeof(text), "CPS4", material_m1, 10.0,
                        increments[i], "", print_block_2d_default, ""),
                    "构造 m=1 不同增量 CPS4 蠕变输入失败");
        snprintf(name, sizeof(name), "mat_2d_creep_time_cps4_%d.inp",
                 increments[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.increment_count == increments[i] &&
                      result.history_count == increments[i],
                  "m=1 二维蠕变应完成指定固定增量");
        creep_reference_state(1, 10.0, 1000.0, 0.3, 1.0e-4, 2.0, 1.0,
                              increments[i], dt, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5 &&
                      creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                  "m=1 二维蠕变应满足各增量向后欧拉解析递推");
        saved_ux[i] = result.displacements[3];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    MAT_CHECK(saved_ux[0] > saved_ux[1],
              "m=1 时间硬化粗步长二维蠕变位移应大于细步长");

    MAT_REQUIRE(build_2d_case(text, sizeof(text),
                              plane_stress_strip_mesh_2d, material_m0,
                              plane_strip_section_2d,
                              "*BOUNDARY\nLEFT,1,1\n1,2,2\n2,2,2\n3,2,2\n",
                              amplitude, "", "*STATIC", "0.1,1.,0.01,0.2",
                              "*CLOAD,AMPLITUDE=A1\n3,1,5.\n6,1,5.\n", "",
                              print_block_2d_default, ""),
                "构造二维蠕变自适应分析步输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_mat_case("mat_2d_creep_time_adaptive.inp", text, &model,
                          &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.increment_count >= 5 &&
                  result.max_free_residual < 1.0e-5 &&
                  result.final_load_factor == 1.0,
              "二维蠕变自适应分析步应完成多增量并收敛");
    creep_reference_state(1, 10.0, 1000.0, 0.3, 1.0e-3, 1.0, 0.0, 10, 0.1,
                          stress, strain);
    creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                         &strain_error);
    MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5,
              "二维蠕变自适应分析步最终状态应与 m=0 解析解一致");
    MAT_CHECK(fabs(result.displacements[2 * 3] - strain[0] * 2.0) < 1.0e-5,
              "二维蠕变自适应分析步最终位移应符合解析总应变");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维 Norton 蠕变的温度相关材料路径与结果输出。
 * 第一部分在初温 100 度下对 CPE4/CPS4/CAX4 施加常轴力，验证按 100 度端点
 * 蠕变曲线 A=3e-4 更新并符合解析状态；第二部分在平面应力 CPS4 自由热膨胀
 * 下施加 0 到 100 度温度 ramp，验证温度相关 *ELASTIC 与 *EXPANSION 的 secant
 * 热应变扣除、零应力和零蠕变；第三部分在平面应变 CPE4 条带上施加固定横向
 * 位移、线性增长轴向位移和 0 到 100 度温度 ramp，按增量历史重放温度相关
 * 材料的机械应变更新并比较最终应力/总应变，同时写出 DAT/FRD 检查 NT、ROT、
 * 应力、应变、PEEQ 保持零和节点外推。
 */
void test_2d_creep_temperature(void)
{
    static const char *const initial_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*CREEP\n1e-4,2.,0.,0.\n3e-4,2.,0.,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_material =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n1000.,0.3,0.\n2000.,0.3,100.\n"
        "*EXPANSION\n1.e-5,0.\n2.e-5,100.\n"
        "*CREEP\n1.e-4,2.,0.,0.\n5.e-4,2.,0.,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const free_boundary =
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n";
    static const char *const ramp_boundary =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.02\n";
    static const char *const temperature_step = "*TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_print =
        "*NODE PRINT,NSET=NALL\nU,RF,NT,ROT\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const ramp_file =
        "*NODE FILE\nU,NT,ROT\n*EL FILE\nS,E,PEEQ\n";
    static const char *const initial_types[3] = {"CPE4", "CPS4", "CAX4"};
    const double pi = 3.14159265358979323846;
    char text[8192];
    char name[128];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial resolved;
    CcxMaterialHistory history;
    CcxMaterialPointResult replay;
    CcxMaterialPointResult point_result;
    double stress[6];
    double strain[6];
    double total_strain[6];
    double thermal[6];
    double mechanical[6];
    double stress_error;
    double strain_error;
    double nodal_stress_error;
    double nodal_strain_error;
    double sum_x;
    double sum_y;
    double tolerance;
    double time;
    double previous_time;
    double temperature;
    double nodal_peeq[64];
    int status;
    int i;
    int j;
    int e;
    int ip;
    int zero;

    for (i = 0; i < 3; ++i) {
        CcxElementType type;
        int axisymmetric;
        int family;
        double total_force;

        MAT_REQUIRE(ccx_element_type_from_name(initial_types[i], &type),
                    "初温二维蠕变类型名应有效");
        axisymmetric = ccx_element_type_is_axisymmetric(type);
        family = axisymmetric ? 2 : (strncmp(initial_types[i], "CPS", 3) == 0
                                         ? 1
                                         : 0);
        total_force = 10.0 * (axisymmetric ? 3.0 * pi : 1.0);
        MAT_REQUIRE(build_2d_type_creep_load_case(
                        text, sizeof(text), initial_types[i], initial_material,
                        total_force, 5, "", print_block_2d_default, ""),
                    "构造初温二维蠕变算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_temp_init_%s.inp",
                 initial_types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.increment_count == 5 &&
                      result.max_free_residual < 1.0e-5,
                  "初温二维蠕变应完成固定增量并满足残差");
        creep_reference_state(family, 10.0, 1000.0, 0.3, 3.0e-4, 2.0, 0.0,
                              5, 0.2, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5 &&
                      creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                  "初温二维蠕变应力和应变应按 100 度蠕变曲线解析");
        creep_reaction_sums(&model, &result, &sum_x, &sum_y);
        tolerance = 1.0e-4 * fmax(1.0, fabs(total_force));
        if (axisymmetric) {
            MAT_CHECK(fabs(sum_y + total_force) < tolerance &&
                          fabs(sum_x) < tolerance,
                      "初温轴对称蠕变反力应平衡轴力");
        } else {
            MAT_CHECK(fabs(sum_x + total_force) < tolerance &&
                          fabs(sum_y) < tolerance,
                      "初温平面蠕变反力应平衡轴力");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_stress_quad_mesh_2d,
                              ramp_material, plane_strip_section_2d,
                              free_boundary, "", "", "*STATIC,DIRECT",
                              "0.1,1.,0.1,0.1", "", temperature_step,
                              print_block_2d_default, ""),
                "构造二维蠕变自由热膨胀输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_mat_case("mat_2d_creep_temp_free.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 && result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-5,
              "二维蠕变自由热膨胀应完成多增量并收敛");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j]) < 1.0e-6,
                  "二维蠕变自由热膨胀应力应为零");
        MAT_CHECK(fabs(result.element_plastic_strain[j]) < 1.0e-12,
                  "二维蠕变自由热膨胀塑性应变应为零");
        stress[j] = 0.0;
        strain[j] = 0.0;
    }
    strain[0] = 0.002;
    strain[1] = 0.002;
    strain[2] = 0.002;
    MAT_CHECK(fabs(result.element_strain[0] - 0.002) < 1.0e-8 &&
                  fabs(result.element_strain[1] - 0.002) < 1.0e-8 &&
                  fabs(result.element_strain[2] - 0.002) < 1.0e-8,
              "二维蠕变自由热膨胀总应变应为温度相关 secant 热应变");
    MAT_CHECK(fabs(result.displacements[2 * 3] - 0.002) < 1.0e-8 &&
                  fabs(result.displacements[2 * 3 + 1] - 0.002) < 1.0e-8,
              "二维蠕变自由热膨胀节点位移应符合热应变");
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) < 1.0e-12,
              "二维蠕变自由热膨胀 PEEQ 应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              ramp_material, plane_strip_section_2d,
                              ramp_boundary, "", "", "*STATIC,DIRECT",
                              "0.1,1.,0.1,0.1", "", temperature_step,
                              ramp_print, ramp_file),
                "构造二维蠕变温度 ramp 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_mat_case("mat_2d_creep_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-5,
              "二维蠕变温度 ramp 应完成多增量并满足残差");
    ccx_material_history_init(&history);
    memset(&replay, 0, sizeof(replay));
    previous_time = 0.0;
    for (i = 0; i < result.history_count; ++i) {
        time = result.history_times[i];
        temperature = 100.0 * time;
        status = ccx_material_resolve_temperature(
            &model.materials[0], temperature, &resolved, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_elastic_thermal_strain_temperature(
            &model.materials[0], temperature, 0.0, thermal, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        memset(total_strain, 0, sizeof(total_strain));
        total_strain[0] = 0.01 * time;
        for (j = 0; j < 6; ++j) {
            mechanical[j] = total_strain[j] - thermal[j];
        }
        status = ccx_material_solid_update_step(
            &resolved, mechanical, &history, time - previous_time, time,
            &point_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        history = point_result.history;
        replay = point_result;
        previous_time = time;
    }
    MAT_CHECK(fabs(result.history_times[result.history_count - 1] - 1.0) <
                  1.0e-12,
              "二维蠕变温度 ramp 最终分析步时间应为 1");
    for (e = 0; e < model.element_count; ++e) {
        int offset = (int)result.element_ip_offset[e];
        int count = result.element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            for (j = 0; j < 6; ++j) {
                double actual =
                    result.element_stress[((size_t)offset + (size_t)ip) * 6 +
                                          (size_t)j];
                double scale = fmax(1.0, fabs(replay.stress[j]));
                MAT_CHECK(fabs(actual - replay.stress[j]) <= 1.0e-5 * scale,
                          "二维蠕变温度 ramp 应力应与增量历史重放一致");
                MAT_CHECK(fabs(result.element_strain[
                                   ((size_t)offset + (size_t)ip) * 6 +
                                   (size_t)j] -
                               total_strain[j]) < 1.0e-8,
                          "二维蠕变温度 ramp 总应变应符合规定位移");
            }
        }
    }
    stress_error = 0.0;
    for (j = 0; j < 6; ++j) {
        stress[j] = replay.stress[j];
        strain[j] = total_strain[j];
    }
    creep_nodal_field_error(&result, &model, stress, strain,
                            &nodal_stress_error, &nodal_strain_error);
    MAT_CHECK(nodal_stress_error < 1.0e-5 &&
                  nodal_strain_error < 1.0e-5,
              "二维蠕变温度 ramp 节点外推应与解析均匀场一致");
    zero = 1;
    for (e = 0; e < model.element_count; ++e) {
        int offset = (int)result.element_ip_offset[e];
        int count = result.element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            if (fabs(result.element_equivalent_plastic_strain[
                         (size_t)offset + (size_t)ip]) > 1.0e-12) {
                zero = 0;
            }
            for (j = 0; j < 6; ++j) {
                if (fabs(result.element_plastic_strain[
                             ((size_t)offset + (size_t)ip) * 6 +
                             (size_t)j]) > 1.0e-12) {
                    zero = 0;
                }
            }
        }
    }
    MAT_CHECK(zero == 1, "二维蠕变温度 ramp PEEQ 与塑性应变应保持零");
    snprintf(base, sizeof(base), "%s/mat_2d_creep_temp_ramp",
             g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "temperatures for set NALL and time") &&
                  file_contains(path, "         1  1.000000E+02") &&
                  file_contains(path, "rotations (rotx,roty,rotz)") &&
                  file_contains(path, "equivalent plastic strain"),
              "二维蠕变温度 ramp DAT 应包含温度、转角、应力和 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  ROT") &&
                  file_contains(path, " -4  NDTEMP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE") &&
                  file_contains(path, " -1         1 1.00000E+02"),
              "二维蠕变温度 ramp FRD 应包含位移、转角、温度、应力和应变块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取二维蠕变温度 ramp FRD 的 PE 标量块");
    for (i = 0; i < (int)model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i]) < 1.0e-9,
                  "二维蠕变 FRD 节点 PEEQ 应为零");
        MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i]) <
                      1.0e-12,
                  "二维蠕变节点平均 PEEQ 应为零");
    }
    MAT_CHECK(fabs(result.nodal_stress[0] - replay.stress[0]) <
                  1.0e-5 * fmax(1.0, fabs(replay.stress[0])),
              "二维蠕变温度 ramp 节点平均应力应与均匀场一致");
    MAT_CHECK(fabs(result.rotations[0]) < 1.0e-12 &&
                  fabs(result.rotations[1]) < 1.0e-12 &&
                  fabs(result.rotations[2]) < 1.0e-12,
              "二维蠕变节点转角应保持零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试轴对称厚壁圆筒内压 Norton 蠕变下完全积分与减缩积分单元的一致性。
 * 比较 CAX4R 与 CAX4、CAX8R 与 CAX8 的内壁径向位移并检查积分点数量、残差、
 * PEEQ 保持零和 CAX8R 双线性节点外推；同时比较较小蠕变系数算例确认有限
 * 蠕变使内壁径向位移增大、应力重分布仍在合理范围。
 */
void test_2d_creep_axisym_cylinder(void)
{
    static const char *const types[4] = {"CAX4", "CAX4R", "CAX8", "CAX8R"};
    static const int expected_ip[4] = {4, 1, 9, 4};
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*CREEP\n1e-7,2.,0.\n";
    static const char *const small_creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*CREEP\n1e-30,2.,0.\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double inner[4];
    double small_inner;
    double max_peeq;
    int status;
    int i;
    int e;
    int ip;
    int j;
    int node;

    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_axisym_cylinder_creep_case(
                        text, sizeof(text), types[i], creep_material),
                    "构造轴对称圆筒蠕变输入失败");
        snprintf(name, sizeof(name), "mat_2d_creep_cylinder_%s.inp",
                 types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.increment_count == 20 &&
                      result.max_free_residual < 1.0e-5,
                  "轴对称圆筒蠕变应完成二十固定增量并满足残差");
        MAT_CHECK(model.element_count > 0 &&
                      result.element_ip_count[0] == expected_ip[i],
                  "轴对称圆筒蠕变积分点数量应正确");
        max_peeq = 0.0;
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            for (ip = 0; ip < count; ++ip) {
                max_peeq = fmax(max_peeq,
                                fabs(result.element_equivalent_plastic_strain[
                                    (size_t)offset + (size_t)ip]));
                for (j = 0; j < 6; ++j) {
                    MAT_CHECK(fabs(result.element_plastic_strain[
                                       ((size_t)offset + (size_t)ip) * 6 +
                                       (size_t)j]) < 1.0e-12,
                              "轴对称圆筒蠕变塑性应变输出应保持零");
                }
                MAT_CHECK(isfinite(result.element_stress[
                                       ((size_t)offset + (size_t)ip) * 6]),
                          "轴对称圆筒蠕变积分点应力应为有限数");
            }
        }
        MAT_CHECK(max_peeq < 1.0e-12,
                  "轴对称圆筒蠕变 PEEQ 应保持零");
        inner[i] = result.displacements[0];
        MAT_CHECK(isfinite(inner[i]) && inner[i] > 0.0,
                  "轴对称圆筒蠕变内壁径向位移应为正有限值");
        if (i == 3) {
            double accum_stress[64 * 6];
            double weights[64];
            for (node = 0; node < (int)model.node_count; ++node) {
                for (j = 0; j < 6; ++j) {
                    accum_stress[node * 6 + (size_t)j] = 0.0;
                }
                weights[node] = 0.0;
            }
            for (e = 0; e < (int)model.element_count; ++e) {
                const CcxElement *element = &model.elements[e];
                CcxSolidGeometry geometry;
                double coordinates[CCX_MAX_ELEMENT_NODES][3];
                double local_stress[CCX_MAX_ELEMENT_NODES * 6];
                double point_stress[27 * 6];
                int ip_count = result.element_ip_count[e];
                int offset = (int)result.element_ip_offset[e];
                for (node = 0; node < element->node_count; ++node) {
                    for (j = 0; j < 3; ++j) {
                        coordinates[node][j] =
                            model.nodes[element->node_index[node]].xyz[j];
                    }
                }
                status = ccx_solid_geometry_init(
                    element->type, (const double (*)[3])coordinates,
                    element->node_count, 1.0, &geometry, &error);
                MAT_REQUIRE(status == CCX_OK, error.message);
                for (ip = 0; ip < ip_count; ++ip) {
                    for (j = 0; j < 6; ++j) {
                        point_stress[ip * 6 + j] = result.element_stress[
                            ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    }
                }
                status = ccx_solid_extrapolate_to_nodes(
                    &geometry, point_stress, ip_count, local_stress, 6,
                    &error);
                MAT_REQUIRE(status == CCX_OK, error.message);
                for (node = 0; node < element->node_count; ++node) {
                    int global_node = (int)element->node_index[node];
                    for (j = 0; j < 6; ++j) {
                        accum_stress[global_node * 6 + (size_t)j] +=
                            local_stress[node * 6 + (size_t)j];
                    }
                    weights[global_node] += 1.0;
                }
            }
            for (node = 0; node < (int)model.node_count; ++node) {
                for (j = 0; j < 6; ++j) {
                    double expected =
                        accum_stress[node * 6 + (size_t)j] / weights[node];
                    MAT_CHECK(fabs(result.nodal_stress[node * 6 + (size_t)j] -
                                   expected) <=
                                  1.0e-5 * fmax(1.0, fabs(expected)),
                              "CAX8R 蠕变节点应力应按双线性外推并平均");
                }
                MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[node]) <
                              1.0e-12,
                          "CAX8R 蠕变节点 PEEQ 应保持零");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    MAT_CHECK(fabs(inner[1] - inner[0]) <= 1.0e-2 * fabs(inner[0]),
              "CAX4R 厚壁圆筒蠕变内壁位移应与 CAX4 一致");
    MAT_CHECK(fabs(inner[3] - inner[2]) <= 1.0e-2 * fabs(inner[2]),
              "CAX8R 厚壁圆筒蠕变内壁位移应与 CAX8 一致");

    MAT_REQUIRE(build_axisym_cylinder_creep_case(
                    text, sizeof(text), "CAX4", small_creep_material),
                "构造轴对称圆筒极小蠕变参考输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_mat_case("mat_2d_creep_cylinder_small.inp", text, &model,
                          &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    small_inner = result.displacements[0];
    MAT_CHECK(inner[0] > small_inner &&
                  fabs(inner[0] - small_inner) > 1.0e-7,
              "有限蠕变应使厚壁圆筒内壁径向位移大于极小蠕变参考");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维减缩单元在 Norton 蠕变路径下的沙漏稳定性与均匀场一致性。
 * CPS4R/CPE4R/CAX4R 分别以极小蠕变系数非线性路径与同一弹性沙漏算例比较
 * 位移和反力；再以有限蠕变系数检查收敛、单积分点数量、PEEQ 保持零和反力
 * 平衡，确认单点减缩单元的沙漏稳定项在蠕变材料更新下仍保持有效。
 */
void test_2d_creep_reduced_hourglass(void)
{
    static const char *const types[3] = {"CPS4R", "CPE4R", "CAX4R"};
    static const char *const elastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    static const char *const tiny_creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*CREEP\n1e-20,1.,0.\n";
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*CREEP\n1e-8,1.,0.\n";
    char text[8192];
    char name[128];
    CcxModel linear_model;
    CcxAnalysisSpec linear_spec;
    CcxStaticResult linear_result;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement[12];
    double linear_reaction[12];
    double sum_x;
    double sum_y;
    int status;
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[i], elastic_material, 1),
                    "构造减缩蠕变弹性参考沙漏算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_hg_el_%s.inp", types[i]);
        ccx_error_init(&error);
        ccx_model_init(&linear_model);
        ccx_analysis_spec_init(&linear_spec);
        ccx_static_result_init(&linear_result);
        status = run_mat_case(name, text, &linear_model, &linear_spec,
                              &linear_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (j = 0; j < 12; ++j) {
            linear_displacement[j] = linear_result.displacements[j];
            linear_reaction[j] = linear_result.reactions[j];
        }
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);

        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[i], tiny_creep_material, 0),
                    "构造减缩极小蠕变沙漏算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_hg_tiny_%s.inp",
                 types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.element_ip_count[0] == 1 &&
                      result.max_free_residual < 1.0e-5,
                  "减缩单元极小蠕变非线性路径应满足残差和单积分点");
        for (j = 0; j < 12; ++j) {
            MAT_CHECK(fabs(result.displacements[j] - linear_displacement[j]) <=
                          1.0e-7 * fmax(1.0, fabs(linear_displacement[j])),
                      "减缩单元极小蠕变位移应与含沙漏弹性解一致");
            MAT_CHECK(fabs(result.reactions[j] - linear_reaction[j]) <=
                          1.0e-5 * fmax(1.0, fabs(linear_reaction[j])),
                      "减缩单元极小蠕变反力应与含沙漏弹性解一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[i], creep_material, 0),
                    "构造减缩有限蠕变沙漏算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_hg_%s.inp", types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.element_ip_count[0] == 1 &&
                      result.increment_count == 10 &&
                      result.max_free_residual < 1.0e-5,
                  "减缩有限蠕变沙漏算例应收敛并保持单积分点");
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) <
                      1.0e-12 &&
                      fabs(result.element_plastic_strain[0]) < 1.0e-12,
                  "减缩蠕变沙漏算例 PEEQ 与塑性应变应保持零");
        creep_reaction_sums(&model, &result, &sum_x, &sum_y);
        if (types[i][0] == 'C') {
            if (types[i][1] == 'A') {
                MAT_CHECK(fabs(sum_x) < 1.0e-4,
                          "CAX4R 蠕变沙漏算例径向自由反力合力应为零");
            } else {
                MAT_CHECK(fabs(sum_y) < 1.0e-4,
                          "平面减缩蠕变沙漏算例横向反力合力应为零");
            }
        }
        MAT_CHECK(isfinite(result.displacements[2]) &&
                      isfinite(result.displacements[3]),
                  "减缩蠕变沙漏算例位移应为有限数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试平面应变固定横向位移常轴力 Norton 蠕变解析响应。
 * 对 CPE4 和 CPE4R 两单元条带固定全部节点 y 位移并施加恒定右端轴力，使平面
 * 应变和横向总应变均为零；检查横向应力按 Δs=0.5EΔλ/(1-ν) 演化、轴向总应变
 * 增大、节点位移、反力平衡、积分点应力和 PEEQ 保持零。材料为 n=2、m=1。
 */
void test_2d_creep_plane_strain_fixed_lateral(void)
{
    static const char *const meshes[2] = {plane_strip_mesh_2d,
                                          plane_strain_cpe4r_strip_mesh_2d};
    static const char *const types[2] = {"CPE4", "CPE4R"};
    static const char *const material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n";
    static const char *const amplitude = "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error;
    double strain_error;
    double sum_x;
    double sum_y;
    int status;
    int i;

    for (i = 0; i < 2; ++i) {
        MAT_REQUIRE(build_2d_case(
                        text, sizeof(text), meshes[i], material,
                        plane_strip_section_2d,
                        "*BOUNDARY\nLEFT,1,1\nNALL,2,2\n", amplitude, "",
                        "*STATIC,DIRECT", "0.1,1.,0.1,0.1",
                        "*CLOAD,AMPLITUDE=A1\n3,1,5.\n6,1,5.\n", "",
                        print_block_2d_default, ""),
                    "构造平面应变固定横向蠕变输入失败");
        snprintf(name, sizeof(name), "mat_2d_creep_fixed_lateral_%s.inp",
                 types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.increment_count == 10 &&
                      result.max_free_residual < 1.0e-5,
                  "固定横向平面应变蠕变应完成十增量并满足残差");
        creep_reference_state(3, 10.0, 1000.0, 0.3, 1.0e-4, 2.0, 1.0, 10,
                              0.1, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5,
                  "固定横向平面应变蠕变应力和总应变应符合解析值");
        MAT_CHECK(creep_displacement_error(&model, &result, strain) <
                      1.0e-5,
                  "固定横向平面应变蠕变轴向位移应符合解析值");
        MAT_CHECK(fabs(result.element_strain[1]) < 1.0e-10 &&
                      fabs(result.element_strain[2]) < 1.0e-10,
                  "固定横向平面应变蠕变横向和面外总应变应为零");
        MAT_CHECK(result.element_stress[2] > 0.0 &&
                      result.element_stress[2] < 10.0,
                  "固定横向平面应变蠕变面外约束应力应为正且小于轴向应力");
        creep_reaction_sums(&model, &result, &sum_x, &sum_y);
        MAT_CHECK(fabs(sum_x + 10.0) < 1.0e-4 &&
                      fabs(sum_y) < 1.0e-4,
                  "固定横向平面应变蠕变反力应平衡轴力且横向合力为零");
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) <
                      1.0e-12,
                  "固定横向平面应变蠕变 PEEQ 应保持零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

