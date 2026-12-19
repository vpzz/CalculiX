#include "test_dynamics_common.h"

/* 阶段158：显式动力学质量less接触（无摩擦/摩擦、线性和 NLGEOM）测试。 */
#define S158_MESH                                                              \
    "*NODE,NSET=NALL\n"                                                        \
    "1,1,1,0\n2,1,0,0\n3,1,0,1\n4,1,1,1\n"                                    \
    "5,0,1,0\n6,0,0,0\n7,0,0,1\n8,0,1,1\n"                                    \
    "9,0.75,0.75,1\n10,0.75,0.25,1\n11,0.75,0.25,1.5\n12,0.75,0.75,1.5\n"    \
    "13,0.25,0.75,1\n14,0.25,0.25,1\n15,0.25,0.25,1.5\n16,0.25,0.75,1.5\n"    \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                       \
    "2,9,10,11,12,13,14,15,16\n"                                              \
    "*SURFACE,NAME=SSL\n2,S3\n*SURFACE,NAME=SMAST\n1,S5\n"
#define S158_INTERACTION                                                      \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=MASSLESS\nSSL,SMAST\n"               \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n"
#define S158_MATERIAL                                                         \
    "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.\n*DENSITY\n7.8E-9\n"             \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S158_FIX_ALL                                                          \
    "*BOUNDARY\n1,1,3\n2,1,3\n5,1,3\n6,1,3\n"
#define S158_FIX_TOP                                                          \
    "*NSET,NSET=NTOP\n11,12,15,16\n*BOUNDARY\nNTOP,1,2\n"
#define S158_OUT                                                              \
    "*NODE PRINT,NSET=N1,FREQUENCY=1\nU\n*EL FILE,NSET=N1\nENER\n"

/*
 * 运行两方块显式质量less接触算例并返回最终节点 11 位移与快照数。
 * name：输入文件名；text：输入文本；nlgeom：是否检查 NLGEOM 标记；
 * disp：输出末快照节点 11 的 x/z 位移；result 等由调用方释放。
 * 返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int s158_run(const char *name, const char *text,
                    CcxModel *model, CcxAnalysisSpec *spec,
                    CcxStaticResult *result, CcxError *error,
                    double *disp_x, double *disp_z)
{
    int status = run_dyn_case(name, text, model, spec, result, error);
    ccx_int last;
    const double *u;

    if (status != CCX_OK) {
        return status;
    }
    if (result->dynamic_output_count <= 0 || result->dynamic_displacements == NULL) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "质量less算例没有快照");
        return error->code;
    }
    last = result->dynamic_output_count - 1;
    u = &result->dynamic_displacements[
        (size_t)last * (size_t)model->node_count * 6];
    *disp_x = u[10 * 6];
    *disp_z = u[10 * 6 + 2];
    return CCX_OK;
}

/*
 * 检查显式线性质量less接触：首步无穿透、位移与参考一致、能量与步长。
 * 无入参；通过断言记录检查结果。
 */
void test_stage158_linear_massless_contact(void)
{
    static const char *const text =
        S158_MESH S158_INTERACTION S158_MATERIAL S158_FIX_ALL S158_FIX_TOP
        "*NSET,NSET=N1\n11\n"
        "*STEP,INC=20\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7,,2.5E-8\n"
        "*DLOAD\n2,P5,100.\n" S158_OUT "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double dx;
    double dz;
    int status;

    status = s158_run("stage158_lin.inp", text, &model, &spec, &result,
                      &error, &dx, &dz);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_explicit && result.is_dynamic &&
                  result.dynamic_increment_count == 10 &&
                  result.dynamic_output_count == 10,
              "线性质量less接触应完成 10 个显式时间增量");
    DYN_CHECK(fabs(result.dynamic_max_time_step - 2.5e-8) < 1.0e-18 &&
                  fabs(result.dynamic_times[0] - 2.5e-8) < 1.0e-18,
              "显式质量less接触时间步应按最大增量 2.5e-8 选取");
    DYN_CHECK(fabs(dx) < 1.0e-15, "无摩擦显式接触 x 位移应为零");
    DYN_CHECK(fabs(dz + 6.272129e-4) < 2.0e-8,
              "末步节点 11 z 位移应匹配官方 contact15lin 参考");
    DYN_CHECK(result.dynamic_energies != NULL &&
                  result.dynamic_energies[9 * model.node_count + 10] > 0.0,
              "质量less接触应保存正的能量结果");
    {
        const double *u0 = &result.dynamic_displacements[0];
        DYN_CHECK(fabs(u0[10 * 6 + 2] + 4.807692e-5) < 1.0e-10,
                  "首步节点 11 z 位移应匹配质量less一致质量参考");
        {
            double master_z = 0.25 * (u0[2 * 6 + 2] + u0[3 * 6 + 2] +
                                      u0[6 * 6 + 2] + u0[7 * 6 + 2]);
            DYN_CHECK(fabs(u0[8 * 6 + 2] - master_z) < 1.0e-12,
                      "首步从节点与主面加权法向位移应保持一致无穿透");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查显式 NLGEOM 质量less接触与线性结果差异及参考一致性。
 * 无入参；通过断言记录检查结果。
 */
void test_stage158_nlgeom_massless_contact(void)
{
    static const char *const text =
        S158_MESH S158_INTERACTION S158_MATERIAL S158_FIX_ALL S158_FIX_TOP
        "*NSET,NSET=N1\n11\n"
        "*STEP,INC=20,NLGEOM\n*DYNAMIC,EXPLICIT\n"
        "1.E-8,2.5E-7,,2.5E-8\n*DLOAD\n2,P5,100.\n"
        S158_OUT "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double dx;
    double dz;
    int status;

    status = s158_run("stage158_nl.inp", text, &model, &spec, &result,
                      &error, &dx, &dz);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_nonlinear && result.is_explicit &&
                  result.dynamic_increment_count == 10,
              "NLGEOM 质量less接触应完成显式几何非线性时间积分");
    DYN_CHECK(fabs(dz + 6.292818e-4) < 2.0e-8,
              "NLGEOM 末步节点 11 z 位移应匹配官方 contact15 参考");
    DYN_CHECK(fabs(dz + 6.272129e-4) > 1.0e-6,
              "NLGEOM 与线性显式质量less接触结果应有可分辨差异");
    DYN_CHECK(fabs(dx) < 1.0e-14, "无摩擦 NLGEOM 接触 x 位移应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查带库仑摩擦与振幅 CLOAD 的显式质量less接触 NLGEOM 响应。
 * 无入参；通过断言记录检查结果。
 */
void test_stage158_friction_massless_contact(void)
{
    static const char *const text =
        S158_MESH S158_INTERACTION "*FRICTION\n0.2\n" S158_MATERIAL
        "*AMPLITUDE,NAME=A1\n0.,0.,5.E-6,1.\n"
        S158_FIX_ALL
        "*NSET,NSET=N1\n11\n"
        "*STEP,INC=20,NLGEOM\n*DYNAMIC,EXPLICIT\n"
        "1.E-8,2.5E-7,,2.5E-8\n"
        "*DLOAD\n2,P5,100.\n"
        "*CLOAD,AMPLITUDE=A1\n15,1,1.\n16,1,1.\n"
        S158_OUT "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double dx;
    double dz;
    int status;

    status = s158_run("stage158_fric.inp", text, &model, &spec, &result,
                      &error, &dx, &dz);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_nonlinear && result.dynamic_increment_count == 10,
              "摩擦质量less接触应完成 NLGEOM 显式增量");
    DYN_CHECK(fabs(dx - 2.812290e-6) < 2.0e-9,
              "摩擦与振幅 CLOAD 的节点 11 x 位移应匹配 contact16 参考");
    DYN_CHECK(fabs(dz + 6.304125e-4) < 2.0e-8,
              "摩擦质量less接触节点 11 z 位移应匹配 contact16 参考");
    DYN_CHECK(fabs(dx) > 1.0e-8, "摩擦接触应产生非零切向位移");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查质量less接触从节点固定约束冲突与接触对缺失相互作用错误。
 * 无入参；通过断言记录检查结果。
 */
void test_stage158_massless_runtime_errors(void)
{
    static const char *const fixed_slave =
        S158_MESH S158_INTERACTION S158_MATERIAL S158_FIX_ALL
        "*BOUNDARY\n9,3,3\n*NSET,NSET=N1\n11\n"
        "*STEP,INC=5\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7\n*END STEP\n";
    static const char *const linear_nl =
        S158_MESH S158_INTERACTION S158_MATERIAL S158_FIX_ALL S158_FIX_TOP
        "*NSET,NSET=N1\n11\n"
        "*STEP,INC=20,NLGEOM\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_dyn_case("stage158_fixed.inp", fixed_slave, &model, &spec,
                            &error);
    if (status == CCX_OK) {
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
    }
    DYN_CHECK(status != CCX_OK && strstr(error.message, "固定或约束") != NULL,
              "质量less 接触从节点固定自由度应明确拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_dyn_case("stage158_zero.inp", linear_nl, &model, &spec,
                            &error);
    if (status == CCX_OK) {
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
    }
    DYN_CHECK(status == CCX_OK && result.dynamic_increment_count >= 1,
              "无载荷 NLGEOM 质量less 接触应可运行并完成时间积分");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
