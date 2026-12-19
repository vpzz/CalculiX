#include "test_core_common.h"

/* 阶段155：瞬态耦合温度-位移关键字解析、选项/数据校验与模型组合校验。 */
#define S155_NODES                                                             \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                 \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
#define S155_ELEM(TYPE)                                                        \
    "*ELEMENT,TYPE=" TYPE ",ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
#define S155_MAT                                                               \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n*EXPANSION\n" \
    "1.E-5\n*CONDUCTIVITY\n1.\n*SPECIFIC HEAT\n1.\n"                        \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S155_INIT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
#define S155_BASE S155_NODES S155_ELEM("C3D8") S155_MAT S155_INIT
#define S155_THERM "*BOUNDARY\nNALL,11,11,0.\n"
#define S155_PAIR                                                              \
    "*NSET,NSET=NSLAV\n1,2,3,4\n*SURFACE,NAME=SMAST\n1,S1\n"              \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"                                \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"    \
    "*SURFACE INTERACTION,NAME=SI1\n"                                        \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7,3.\n"
#define S155_STEP(COUPLED)                                                     \
    "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT" COUPLED "\n"            \
    ".0001,.001\n" S155_THERM "*END STEP\n"

/* 检查默认与 DIRECT/STEADY STATE/SOLVER/DELTMX/ALPHA 解析值及数据行缺省。 */
void test_stage155_coupled_parser(void)
{
    static const char *const default_text =
        S155_BASE S155_STEP("") ;
    static const char *const full_text =
        S155_BASE S155_PAIR "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT,DIRECT,"
        "STEADY STATE,SOLVER=ITERATIVE SCALING,DELTMX=5.,ALPHA=-0.2\n"
        ".0001,.002,0.,.0002\n" S155_THERM "*CONTACT PRINT\nCDIS\n*END STEP\n";
    static const char *const clamp_text =
        S155_BASE S155_STEP("") ;
    static const char *const clamp_lines =
        "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n"
        ".0005,.001,0.,.0002\n" S155_THERM "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char clamped[1024];
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage155_default.inp", default_text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_coupled == 1 && spec.coupled_steady_state == 0 &&
              spec.coupled_direct == 0 && spec.coupled_alpha < -0.049 &&
              spec.coupled_alpha > -0.051 &&
              fabs(spec.coupled_initial_increment - 1.0e-4) < 1e-15 &&
              fabs(spec.coupled_time_period - 1.0e-3) < 1e-15 &&
              fabs(spec.coupled_min_increment - 1.0e-9) < 1e-18 &&
              spec.coupled_max_increment > 1e20 &&
              fabs(spec.coupled_deltmx - 1.0e30) < 1e20 &&
              strcmp(spec.coupled_solver, "SPOOLES") == 0,
          "耦合默认参数应与旧程序一致");
    CHECK(spec.contact_print_cdis == 0, "默认无 *CONTACT PRINT 时不应请求 CDIS");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage155_full.inp", full_text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.coupled_direct == 1 && spec.coupled_steady_state == 1 &&
              fabs(spec.coupled_alpha + 0.2) < 1e-12 &&
              fabs(spec.coupled_deltmx - 5.0) < 1e-12 &&
              fabs(spec.coupled_initial_increment - 1.0e-4) < 1e-15 &&
              fabs(spec.coupled_time_period - 2.0e-3) < 1e-15 &&
              fabs(spec.coupled_min_increment - 2.0e-9) < 1e-18 &&
              fabs(spec.coupled_max_increment - 2.0e-4) < 1e-15 &&
              strcmp(spec.coupled_solver, "ITERATIVE SCALING") == 0,
          "DIRECT/STEADY STATE/SOLVER/DELTMX/ALPHA 与 0 最小增量应正确保存");
    CHECK(spec.contact_print_cdis == 1, "选项组合下的 CDIS 输出应保留");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(clamped, sizeof(clamped), "%s%s", S155_BASE, clamp_lines);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage155_clamp.inp", clamped, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.coupled_direct == 0 &&
              fabs(spec.coupled_initial_increment - 2.0e-4) < 1e-15,
          "非 DIRECT 时初始增量超过最大增量应截断到最大增量");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    (void)clamp_text;
}

/* 检查位置、缺数据、重复、非法选项/时间、组合与模型校验错误。 */
void test_stage155_coupled_errors(void)
{
    static const char *const outside =
        S155_BASE "*COUPLED TEMPERATURE-DISPLACEMENT\n.0001,.001\n";
    static const char *const missing_data =
        S155_BASE "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n"
        S155_THERM "*END STEP\n";
    static const char *const duplicate =
        S155_BASE "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n"
        ".0001,.001\n*COUPLED TEMPERATURE-DISPLACEMENT\n.0001,.001\n"
        S155_THERM "*END STEP\n";
    static const char *const bad_option =
        S155_BASE S155_STEP(",FOO");
    static const char *const bad_solver =
        S155_BASE S155_STEP(",SOLVER=GMRES");
    static const char *const bad_deltmx =
        S155_BASE S155_STEP(",DELTMX=0.");
    static const char *const bad_time =
        S155_BASE "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n"
        "0.,.001\n" S155_THERM "*END STEP\n";
    static const char *const with_static =
        S155_BASE "*STEP\n*STATIC\n*COUPLED TEMPERATURE-DISPLACEMENT\n"
        ".0001,.001\n" S155_THERM "*END STEP\n";
    static const char *const no_init =
        S155_NODES S155_ELEM("C3D8") S155_MAT "\n"
        "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n.0001,.001\n"
        S155_THERM "*END STEP\n";
    static const char *const no_therm =
        S155_BASE "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n"
        ".0001,.001\n*END STEP\n";
    static const char *const c3d8i =
        S155_NODES S155_ELEM("C3D8I") S155_MAT S155_INIT
        "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n.0001,.001\n"
        S155_THERM "*END STEP\n";
    static const char *const friction =
        S155_BASE "*SURFACE,NAME=SMAST\n1,S1\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNALL\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7,3.\n"
        "*FRICTION\n0.2\n"
        "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n.0001,.001\n"
        S155_THERM "*END STEP\n";

    expect_parse_failure("stage155_outside.inp", outside,
                         "必须位于未结束的 *STEP");
    expect_parse_failure("stage155_missing.inp", missing_data, "缺少数据行");
    expect_parse_failure("stage155_duplicate.inp", duplicate, "重复定义");
    expect_parse_failure("stage155_option.inp", bad_option, "不支持选项");
    expect_parse_failure("stage155_solver.inp", bad_solver,
                         "SOLVER 选项不支持");
    expect_parse_failure("stage155_deltmx.inp", bad_deltmx,
                         "DELTMX 必须为正");
    expect_parse_failure("stage155_time.inp", bad_time,
                         "初始增量必须为正");
    expect_parse_failure("stage155_static.inp", with_static,
                         "其他分析类型同时使用尚未支持");
    expect_parse_failure("stage155_noinit.inp", no_init, "尚未支持");
    expect_parse_failure("stage155_notherm.inp", no_therm, "缺少温度边界");
    expect_parse_failure("stage155_c3d8i.inp", c3d8i, "不支持 C3D8I");
    expect_parse_failure("stage155_friction.inp", friction,
                         "不支持 *FRICTION");
}
