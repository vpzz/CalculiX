#include "test_eigen_common.h"

/*
 * 检查 *FREQUENCY,STORAGE=YES/NO/缺省解析、单步频率存储行为以及模态振型
 * 质量归一化。单自由度桁架（固定-自由端，节点横向固定）自由方程质量矩阵
 * 对角项为 rho*A*L/3=1/3，质量归一化后自由端轴向振型幅值应为 sqrt(3)。
 */
void test_modal_storage_and_normalization(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const storage_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const no_storage_step =
        "*STEP\n*FREQUENCY,STORAGE=NO\n1\n*END STEP\n";
    static const char *const default_step =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const amplitude_pre =
        "*AMPLITUDE,NAME=A1,TIME=STEP TIME\n0.,0.,1.,1.\n";
    static const char *const two_dof_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n1,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n3,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n4,2\n"
        "*SPRING,ELSET=ES1\n1\n400.\n"
        "*SPRING,ELSET=ES2\n1\n300.\n"
        "*MASS,ELSET=EM1\n2.\n"
        "*MASS,ELSET=EM2\n3.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double value_storage;
    double value_no_storage;
    double value_default;
    double shape_storage;
    double shape_no_storage;
    double shape_default;
    double mass_value;
    double norm_value;
    int status;

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", base, storage_step) <
                (int)sizeof(text),
            "构造 STORAGE=YES 单步输入失败");
    status = run_eigen_case("eigen_storage_yes.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "单自由度频率存储步应返回一个模态");
    EIGEN_CHECK(spec.frequency_storage == 1 &&
                    fabs(result.eigenvalues[0] - 3000.0) < 1.0e-6 &&
                    fabs(result.mode_shapes[6] - sqrt(3.0)) < 1.0e-8,
                "STORAGE=YES 单步应完成频率求解并按质量归一化振型");
    EIGEN_CHECK(fabs(result.mode_shapes[0]) < 1.0e-14,
                "固定端振型分量应为零");
    mass_value = result.mode_shapes[6] * result.mode_shapes[6] / 3.0;
    norm_value = mass_value;
    EIGEN_CHECK(fabs(norm_value - 1.0) < 1.0e-10,
                "单自由度振型应满足 phi^T M phi = 1");
    value_storage = result.eigenvalues[0];
    shape_storage = result.mode_shapes[6];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", base, no_storage_step) <
                (int)sizeof(text),
            "构造 STORAGE=NO 输入失败");
    status = run_eigen_case("eigen_storage_no.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.frequency_storage == 0,
                "STORAGE=NO 应保持非存储行为");
    value_no_storage = result.eigenvalues[0];
    shape_no_storage = result.mode_shapes[6];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", base, default_step) <
                (int)sizeof(text),
            "构造缺省 STORAGE 输入失败");
    status = run_eigen_case("eigen_storage_default.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.frequency_storage == 0,
                "*FREQUENCY 缺省 STORAGE 应关闭模态存储");
    value_default = result.eigenvalues[0];
    shape_default = result.mode_shapes[6];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_CHECK(fabs(value_storage - value_no_storage) < 1.0e-9 &&
                    fabs(value_storage - value_default) < 1.0e-9 &&
                    fabs(shape_storage - shape_no_storage) < 1.0e-10 &&
                    fabs(shape_storage - shape_default) < 1.0e-10,
                "STORAGE 选项不应改变单步频率结果与归一化振型");

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", base, amplitude_pre,
                     storage_step) < (int)sizeof(text),
            "构造频率存储步含振幅输入失败");
    status = run_eigen_case("eigen_storage_amplitude.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(model.amplitude_count == 1 &&
                    fabs(result.eigenvalues[0] - 3000.0) < 1.0e-6,
                "频率存储步应允许定义但未施加的振幅曲线");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", base, amplitude_pre,
                     default_step) < (int)sizeof(text),
            "构造普通频率步含振幅输入失败");
    EIGEN_CHECK(eigen_expect_error("eigen_frequency_amplitude_reject.inp",
                                   text, "AMPLITUDE"),
                "普通频率步仍应明确拒绝 *AMPLITUDE 模型");

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s", two_dof_base) <
                (int)sizeof(text),
            "构造双自由度弹簧质量存储输入失败");
    status = run_eigen_case("eigen_storage_two_dof.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2,
                  "双自由度独立弹簧质量应返回两个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 100.0) < 1.0e-6 &&
                    fabs(result.eigenvalues[1] - 200.0) < 1.0e-6,
                "双自由度弹簧质量特征值应为 k/m 排序结果");
    {
        double m1 = 2.0;
        double m2 = 3.0;
        double first_node1 = result.mode_shapes[0];
        double first_node2 = result.mode_shapes[1 * 6];
        double second_node1 = result.mode_shapes[1 * 6 * 2 + 0];
        double second_node2 = result.mode_shapes[1 * 6 * 2 + 1 * 6];
        double norm_first =
            m1 * first_node1 * first_node1 +
            m2 * first_node2 * first_node2;
        double norm_second =
            m1 * second_node1 * second_node1 +
            m2 * second_node2 * second_node2;
        double cross =
            m1 * first_node1 * second_node1 +
            m2 * first_node2 * second_node2;

        EIGEN_CHECK(fabs(norm_first - 1.0) < 1.0e-9 &&
                        fabs(norm_second - 1.0) < 1.0e-9 &&
                        fabs(cross) < 1.0e-9,
                    "多自由度模态振型应关于质量矩阵归一化且正交");
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查稳态频响前导 *FREQUENCY,STORAGE=YES 步对零值占位 *CLOAD 的兼容性
 * 以及 *MODAL DAMPING 不能出现在频率步中的限制；同时确认零值占位载荷不改变
 * 质量归一化模态和特征值。
 */
void test_eigen_steady_state_storage(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const plain_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const zero_load_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*CLOAD\n2,1,0.\n*END STEP\n";
    static const char *const damping_in_freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*MODAL DAMPING\n1,0.02\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double baseline_value;
    double baseline_shape;
    int status;

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", base, plain_step) <
                      (int)sizeof(text),
                  "构造基准频率存储输入失败");
    status = run_eigen_case("eigen_steady_plain.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    baseline_value = result.eigenvalues[0];
    baseline_shape = result.mode_shapes[6];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", base, zero_load_step) <
                      (int)sizeof(text),
                  "构造零值占位载荷频率存储输入失败");
    status = run_eigen_case("eigen_steady_zero_load.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(fabs(result.eigenvalues[0] - baseline_value) < 1.0e-9 &&
                    fabs(result.mode_shapes[6] - baseline_shape) < 1.0e-10,
                "频率存储步零值占位 *CLOAD 不应改变特征值与归一化振型");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", base, damping_in_freq) <
                      (int)sizeof(text),
                  "构造频率步模态阻尼拒绝输入失败");
    EIGEN_CHECK(eigen_expect_error("eigen_steady_damping_freq.inp", text,
                                   "未支持"),
                "频率步中 *MODAL DAMPING 应明确报错");
}
