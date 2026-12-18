#include "test_dynamics_common.h"
#include "../../src/analysis/dynamics_internal.h"

/*
 * 阶段135 *DLOAD,NEWTON 单元间引力体力动力学测试。
 */
static const double s135_cube[8][3] = {
    {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
    {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}
};

/*
 * 追加一个 C3D8 单位立方体节点块。
 * buffer、size、used：目标文本与已用长度；base：首节点号；z0：底面高度。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int s135_append_cube(char *buffer, size_t size, size_t *used,
                            int base, double z0)
{
    int i;

    for (i = 0; i < 8; ++i) {
        if (!append_format(buffer, size, used, "%d,%.17g,%.17g,%.17g\n",
                           base + i, s135_cube[i][0], s135_cube[i][1],
                           z0 + s135_cube[i][2])) {
            return 0;
        }
    }
    return 1;
}

/*
 * 构造两 C3D8 立方体 NEWTON 动力输入（单元 1/2，密度 7.8，G=66.7）。
 * buffer、size：输出缓冲区；step：分析步文本；返回值：成功 1，否则 0。
 */
static int s135_pair_text(char *buffer, size_t size, const char *step)
{
    size_t used = 0;
    int ok;

    ok = append_format(buffer, size, &used, "*NODE,NSET=NALL\n");
    ok = ok && s135_append_cube(buffer, size, &used, 1, 0.0);
    ok = ok && s135_append_cube(buffer, size, &used, 9, 2.0);
    ok = ok && append_format(
        buffer, size, &used,
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n7.8\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
        "*PHYSICAL CONSTANTS,NEWTON GRAVITY=66.7\n%s", step);
    return ok;
}

/*
 * 构造三 C3D8 立方体（z=0/2/5，密度 1/2/3，G=1）仅单元 1 为目标的输入。
 * buffer、size：输出缓冲区；返回值：成功 1，否则 0。
 */
static int s135_three_text(char *buffer, size_t size)
{
    size_t used = 0;
    int ok;

    ok = append_format(buffer, size, &used, "*NODE,NSET=NALL\n");
    ok = ok && s135_append_cube(buffer, size, &used, 1, 0.0);
    ok = ok && s135_append_cube(buffer, size, &used, 9, 2.0);
    ok = ok && s135_append_cube(buffer, size, &used, 17, 5.0);
    ok = ok && append_format(
        buffer, size, &used,
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E2\n2,9,10,11,12,13,14,15,16\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n3,17,18,19,20,21,22,23,24\n"
        "*ELSET,ELSET=EALL\n1,2,3\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*MATERIAL,NAME=M2\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*MATERIAL,NAME=M3\n*ELASTIC\n1000.,0.3\n*DENSITY\n3.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M1\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M2\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M3\n"
        "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
        "*STEP\n*DYNAMIC,DIRECT,ALPHA=0.\n1.e-4,1.e-4\n"
        "*DLOAD\n1,NEWTON\n*END STEP\n");
    return ok;
}

/* 检查两立方体质心/质量/加速度、对称刚体位移速度与解析值。 */
void test_stage135_newton_pair_and_api(void)
{
    static const char *const step =
        "*STEP\n*DYNAMIC,DIRECT,ALPHA=0.\n1.e-4,1.e-4\n"
        "*DLOAD\nEALL,NEWTON\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxNewtonCache cache;
    double accel0[3], accel1[3];
    double expected_a = 66.7 * 7.8 / 4.0;
    double expected_u = 0.5 * expected_a * 1.0e-8;
    double expected_v = expected_a * 1.0e-4;
    int status;
    int node;
    size_t base;

    DYN_REQUIRE(s135_pair_text(text, sizeof(text), step),
                "构造两立方体输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case("stage135_pair_api.inp", text, &model, &spec,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    memset(&cache, 0, sizeof(cache));
    status = dyn_newton_cache_build(&model, NULL, &cache, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(cache.count == 2 && fabs(cache.bodies[0].mass - 7.8) < 1e-12 &&
                  fabs(cache.bodies[1].mass - 7.8) < 1e-12,
              "两单位立方体质量应为 rho*V=7.8");
    DYN_CHECK(fabs(cache.bodies[0].centroid[2] - 0.5) < 1e-12 &&
                  fabs(cache.bodies[1].centroid[2] - 2.5) < 1e-12 &&
                  fabs(cache.bodies[0].centroid[0] - 0.5) < 1e-12,
              "两立方体质心应为 (0.5,0.5,0.5)/(0.5,0.5,2.5)");
    status = dyn_newton_acceleration(&model, &cache, 0, accel0, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = dyn_newton_acceleration(&model, &cache, 1, accel1, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(accel0[2] - expected_a) < 1e-9 &&
                  fabs(accel1[2] + expected_a) < 1e-9 &&
                  fabs(accel0[0]) < 1e-14 && fabs(accel0[1]) < 1e-14,
              "两体加速度应为反向等大 G*m/d^2=130.065");
    dyn_newton_cache_free(&cache);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("stage135_pair_run.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count > 0 &&
                    result.dynamic_displacements != NULL &&
                    result.dynamic_velocities != NULL,
                "动力结果应包含末态快照");
    base = (size_t)(result.dynamic_output_count - 1) *
           (size_t)model.node_count * 6;
    for (node = 0; node < 16; ++node) {
        double sign = (node < 8) ? 1.0 : -1.0;
        double uz = result.dynamic_displacements[base + node * 6 + 2];
        double vz = result.dynamic_velocities[base + node * 6 + 2];

        DYN_CHECK(fabs(uz - sign * expected_u) <= 1e-5 * expected_u &&
                      fabs(vz - sign * expected_v) <= 1e-5 * expected_v,
                  "两体节点位移/速度应为解析刚体反向等大值");
    }
    DYN_CHECK(fabs(result.dynamic_displacements[base] +
                   result.dynamic_displacements[base + 8 * 6]) < 1e-14 &&
                  fabs(result.dynamic_velocities[base + 2] +
                       result.dynamic_velocities[base + 8 * 6 + 2]) < 1e-12,
              "两体位移与速度应满足动量对称抵消");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查三体不同密度向量叠加、子集目标仍以全部实体为引力源。 */
void test_stage135_newton_three_body_and_subset(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxNewtonCache cache;
    double a[3];
    double expected_u = 0.5 * 0.62 * 1.0e-8;
    int status;
    int node;
    size_t base;

    DYN_REQUIRE(s135_three_text(text, sizeof(text)),
                "构造三立方体输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case("stage135_three.inp", text, &model, &spec, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(model.dload_count == 1 &&
                  model.dloads[0].element_index == 0,
              "子集目标仅应展开一个 NEWTON 记录");
    memset(&cache, 0, sizeof(cache));
    status = dyn_newton_cache_build(&model, NULL, &cache, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = dyn_newton_acceleration(&model, &cache, 0, a, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(a[2] - 0.62) < 1e-12 && fabs(a[0]) < 1e-14,
              "目标 0 应叠加源 1/2 贡献 2*2/8+3*5/125=0.62");
    status = dyn_newton_acceleration(&model, &cache, 1, a, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(a[2] - (1.0 / 12.0)) < 1e-12,
              "目标 1 应得 -1*2/8+3*3/27=1/12");
    status = dyn_newton_acceleration(&model, &cache, 2, a, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(a[2] + (0.04 + 6.0 / 27.0)) < 1e-12,
              "目标 2 应得 -1*5/125-2*3/27");
    dyn_newton_cache_free(&cache);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("stage135_three_run.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count > 0 &&
                    result.dynamic_displacements != NULL,
                "三体动力结果应包含末态快照");
    base = (size_t)(result.dynamic_output_count - 1) *
           (size_t)model.node_count * 6;
    for (node = 0; node < 24; ++node) {
        double uz = result.dynamic_displacements[base + node * 6 + 2];

        if (node < 8) {
            DYN_CHECK(fabs(uz - expected_u) <= 1e-5 * expected_u,
                      "子集目标单元应获得全部三体源叠加位移");
        } else {
            DYN_CHECK(fabs(uz) <= 1e-14,
                      "非目标实体作为引力源自身不应获得 NEWTON 载荷");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 期望解析或分析失败并检查错误信息包含指定标记。
 * name、text、token、description：输入名、文本、错误标记与说明。
 */
static void s135_expect_failure(const char *name, const char *text,
                                const char *token, const char *description)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case(name, text, &model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, token) != NULL,
              description);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 期望解析成功而动力分析失败并检查错误信息包含指定标记。
 * name、text、token、description：输入名、文本、错误标记与说明。
 */
static void s135_expect_run_failure(const char *name, const char *text,
                                    const char *token,
                                    const char *description)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_dyn_case(name, text, &model, &spec, &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, token) != NULL,
              description);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 NEWTON 动力错误边界：零距离、无/非正 G、密度/目标、组合与校验。 */
void test_stage135_newton_errors(void)
{
    static const char *const dyn =
        "*STEP\n*DYNAMIC,DIRECT\n1.e-4,1.e-4\n*DLOAD\nEALL,NEWTON\n"
        "*END STEP\n";
    char text[8192];
    char pair[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    size_t used;

    DYN_REQUIRE(s135_pair_text(pair, sizeof(pair), dyn),
                "构造两立方体输入失败");
    /* 两单元完全重合节点导致质心距离为零：解析通过、分析明确报错。 */
    used = 0;
    DYN_REQUIRE(append_format(
        text, sizeof(text), &used,
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "2,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n7.8\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
        "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n%s", dyn),
        "构造重合单元输入失败");
    s135_expect_run_failure("stage135_zero_distance.inp", text, "质心重合",
                            "质心距离为零的引力源应明确报错");
    used = 0;
    DYN_REQUIRE(append_format(
        text, sizeof(text), &used,
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"
        "13,0,0,3\n14,1,0,3\n15,1,1,3\n16,0,1,3\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n7.8\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n%s", dyn),
        "构造无引力常数输入失败");
    s135_expect_failure("stage135_no_gravity.inp", text, "NEWTON GRAVITY",
                        "缺少 PHYSICAL CONSTANTS 应报错");
    /* 缺少密度、非实体目标、静态/显式/NLGEOM/振幅/接触组合解析拒绝。 */
    used = 0;
    DYN_REQUIRE(append_format(
        text, sizeof(text), &used,
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
        "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
        "*STEP\n*DYNAMIC,DIRECT\n1.e-4,1.e-4\n*DLOAD\nEALL,NEWTON\n"
        "*END STEP\n"), "构造缺密度输入失败");
    s135_expect_failure("stage135_missing_density.inp", text, "*DENSITY",
                        "目标实体缺少密度应报错");
    used = 0;
    DYN_REQUIRE(append_format(
        text, sizeof(text), &used,
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
        "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
        "*STEP\n*DYNAMIC,DIRECT\n1.e-4,1.e-4\n*DLOAD\nEALL,NEWTON\n"
        "*END STEP\n"), "构造零密度输入失败");
    s135_expect_failure("stage135_zero_density.inp", text, "密度必须为正",
                        "零密度目标应报错");
    used = 0;
    DYN_REQUIRE(append_format(
        text, sizeof(text), &used,
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*DENSITY\n7.8\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M1\n0.01\n"
        "*PHYSICAL CONSTANTS,NEWTON GRAVITY=1.\n"
        "*STEP\n*DYNAMIC,DIRECT\n1.e-4,1.e-4\n*DLOAD\nEALL,NEWTON\n"
        "*END STEP\n"), "构造壳目标输入失败");
    s135_expect_failure("stage135_shell_target.inp", text, "只支持三维实体",
                        "非实体目标应报错");
    used = 0;
    DYN_REQUIRE(append_format(
        text, sizeof(text), &used,
        "%s", pair), "复制两体输入失败");
    /* 直接调用分析校验检查各不支持分析组合与非法引力常数。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case("stage135_validate.inp", pair, &model, &spec,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    spec.has_static = 1;
    ccx_error_init(&error);
    status = ccx_analysis_validate_newton(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "仅支持单分析步") != NULL,
              "校验应拒绝静态步 NEWTON");
    spec.has_static = 0;
    spec.dynamic_explicit = 1;
    ccx_error_init(&error);
    status = ccx_analysis_validate_newton(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "仅支持单分析步") != NULL,
              "校验应拒绝显式动力 NEWTON");
    spec.dynamic_explicit = 0;
    spec.nlgeom = 1;
    ccx_error_init(&error);
    status = ccx_analysis_validate_newton(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "仅支持单分析步") != NULL,
              "校验应拒绝 NLGEOM NEWTON");
    spec.nlgeom = 0;
    spec.step_count = 2;
    ccx_error_init(&error);
    status = ccx_analysis_validate_newton(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "仅支持单分析步") != NULL,
              "校验应拒绝多步 NEWTON");
    spec.step_count = 1;
    spec.has_preload = 1;
    ccx_error_init(&error);
    status = ccx_analysis_validate_newton(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "仅支持单分析步") != NULL,
              "校验应拒绝预载 NEWTON");
    spec.has_preload = 0;
    spec.perturbation = 1;
    ccx_error_init(&error);
    status = ccx_analysis_validate_newton(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "仅支持单分析步") != NULL,
              "校验应拒绝扰动 NEWTON");
    spec.perturbation = 0;
    model.newton_gravity = 0.0;
    ccx_error_init(&error);
    status = ccx_analysis_validate_newton(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "NEWTON GRAVITY") != NULL,
              "校验应拒绝非正引力常数");
    model.newton_gravity = 66.7;
    model.newton_gravity_defined = 0;
    ccx_error_init(&error);
    status = ccx_analysis_validate_newton(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "PHYSICAL CONSTANTS") != NULL,
              "校验应拒绝缺少 PHYSICAL CONSTANTS");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
