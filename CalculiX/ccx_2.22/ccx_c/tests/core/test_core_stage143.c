#include "test_core_common.h"
/* 阶段143：瞬态热传导解析、AMPLITUDE=RAMP 与错误边界测试。 */
#define S143_MESH "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n" "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n" "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n" "*NSET,NSET=FIX\n1,4,5,8\n"
#define S143_MAT "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.,0.\n*DENSITY\n7.8E-9\n" "*SPECIFIC HEAT\n446.E6\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S143_INIT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,5.\n"
#define S143_STEP "*STEP,INC=100,AMPLITUDE=RAMP\n*HEAT TRANSFER\n.01,1000.\n"
#define S143_BASE S143_MESH S143_MAT S143_INIT
#define S143_DEFAULT_STEP "*STEP\n*HEAT TRANSFER\n.5,1.\n*BOUNDARY\nFIX,11,11,5.\n*END STEP\n"
#define S143_SHELL_MESH "*NODE,NSET=NALL\n1,0.,0.\n2,1.,0.\n3,1.,1.\n4,0.,1.\n" "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n" "*MATERIAL,NAME=EL\n*DENSITY\n7800.\n*CONDUCTIVITY\n50.\n" "*SPECIFIC HEAT\n446.\n*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
#define S143_STATIC_MESH S143_MESH "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n" "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S143_FULL_MAT "*NODE,NSET=NALL\n1,1.,0.\n2,2.,0.\n3,2.,1.\n4,1.,1.\n" "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n*NSET,NSET=N1\n1,4\n" "*MATERIAL,NAME=EL\n*DENSITY\n7800.\n*CONDUCTIVITY\n50.\n" "*SPECIFIC HEAT\n446.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n" S143_INIT
/* 检查瞬态关键字、时间数据、材料热容属性、初温、载荷与输出请求正例。 */
void test_stage143_transient_parser_positive(void)
{
    static const char *const text =
        S143_BASE S143_STEP "*BOUNDARY\nFIX,11,11,5.\n"
        "*FILM\n1,F1,-12.,10.e10\n*DFLUX\n1,S2,-10.\n*CFLUX\n1,0,2.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=2\nNT\n"
        "*EL PRINT,ELSET=EALL\nHFL\n*END STEP\n";
    static const char *const step_amp =
        S143_BASE "*STEP,AMPLITUDE=STEP\n*HEAT TRANSFER\n.5,1.\n"
        "*BOUNDARY\nFIX,11,11,5.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage143_transient.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_heat == 1 && spec.heat_steady_state == 0 &&
              spec.step_amplitude == 1 && spec.step_count == 1,
          "瞬态 *HEAT TRANSFER 应置 has_heat、清稳态标志并保存 RAMP");
    CHECK(fabs(spec.heat_initial_increment - 0.01) < 1e-14 &&
              fabs(spec.heat_time_period - 1000.0) < 1e-12 &&
              fabs(spec.heat_min_increment - 0.001) < 1e-14 &&
              fabs(spec.heat_max_increment - 1.0e30) < 1e20 &&
              fabs(spec.step_time - 1000.0) < 1e12,
          "*HEAT TRANSFER .01,1000. 应保存时间与默认最小最大增量");
    CHECK(model.materials[0].conductivity_defined == 1 &&
              fabs(model.materials[0].conductivity - 50.0) < 1e-12 &&
              model.materials[0].density_defined == 1 &&
              fabs(model.materials[0].density - 7.8e-9) < 1e-18 &&
              model.materials[0].specific_heat_defined == 1 &&
              fabs(model.materials[0].specific_heat - 446.0e6) < 1e-3,
          "瞬态材料应保存 *CONDUCTIVITY、*DENSITY 与 *SPECIFIC HEAT");
    CHECK(model.nodes[0].initial_temperature_defined == 1 &&
              fabs(model.nodes[0].initial_temperature - 5.0) < 1e-12 &&
              model.nodes[7].initial_temperature_defined == 1 &&
              fabs(model.nodes[7].initial_temperature - 5.0) < 1e-12,
          "*INITIAL CONDITIONS,TYPE=TEMPERATURE NALL,5. 应保存节点初温");
    CHECK(spec.thermal_boundary_count == 4 &&
              spec.thermal_film_count == 1 &&
              fabs(spec.thermal_films[0].coefficient - 1.0e11) < 1.0 &&
              fabs(spec.thermal_films[0].sink_temperature + 12.0) < 1e-12 &&
              spec.thermal_dflux_count == 1 &&
              spec.thermal_cflux_count == 1,
          "瞬态温度边界、FILM、DFLUX 与 CFLUX 应保存");
    CHECK(spec.node_print_nt == 1 && spec.node_print_rfl == 0 &&
              spec.el_print_hfl == 1 &&
              fabs(spec.node_print_frequency - 2.0) < 1e-12 &&
              strcmp(spec.node_print_nset, "NALL") == 0 &&
              strcmp(spec.el_print_elset, "EALL") == 0,
          "瞬态 NT/HFL 输出与 FREQUENCY=2 请求应保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage143_stepamp.inp", step_amp, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_heat == 1 && spec.heat_steady_state == 0 &&
              spec.step_amplitude == 2 &&
              fabs(spec.heat_initial_increment - 0.5) < 1e-14,
          "*STEP,AMPLITUDE=STEP 瞬态解析应保存 STEP 模式与时间参数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 检查瞬态热传导解析/校验错误边界与不支持组合的明确拒绝。 */
void test_stage143_transient_parser_errors(void)
{
    typedef struct S143ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S143ErrorCase;
    static const S143ErrorCase cases[] = {
        {"s143_nodata.inp", S143_BASE "*STEP\n*HEAT TRANSFER\n*BOUNDARY\n"
         "FIX,11,11,5.\n*END STEP\n", "缺少数据行"},
        {"s143_badtext.inp", S143_BASE "*STEP\n*HEAT TRANSFER\n.01,abc\n"
         "*BOUNDARY\nFIX,11,11,5.\n*END STEP\n", "正的有限数"},
        {"s143_onefield.inp", S143_BASE "*STEP\n*HEAT TRANSFER\n1.\n"
         "*BOUNDARY\nFIX,11,11,5.\n*END STEP\n", "2 到 4"},
        {"s143_zeroinc.inp", S143_BASE "*STEP\n*HEAT TRANSFER\n0.,1.\n"
         "*BOUNDARY\nFIX,11,11,5.\n*END STEP\n", "正的有限数"},
        {"s143_incgtper.inp", S143_BASE "*STEP\n*HEAT TRANSFER\n2.,1.\n"
         "*BOUNDARY\nFIX,11,11,5.\n*END STEP\n", "不能大于"},
        {"s143_nodensity.inp", S143_MESH "*MATERIAL,NAME=EL\n"
         "*CONDUCTIVITY\n50.\n*SPECIFIC HEAT\n446.\n*SOLID SECTION,"
         "ELSET=EALL,MATERIAL=EL\n" S143_INIT S143_DEFAULT_STEP,
         "缺少 *DENSITY"},
        {"s143_nospecific.inp", S143_MESH "*MATERIAL,NAME=EL\n"
         "*CONDUCTIVITY\n50.\n*DENSITY\n7.8\n*SOLID SECTION,"
         "ELSET=EALL,MATERIAL=EL\n" S143_INIT S143_DEFAULT_STEP,
         "缺少 *SPECIFIC HEAT"},
        {"s143_nocond.inp", S143_MESH "*MATERIAL,NAME=EL\n*ELASTIC\n"
         "1000.,0.3\n*DENSITY\n7.8\n*SPECIFIC HEAT\n446.\n*SOLID SECTION,"
         "ELSET=EALL,MATERIAL=EL\n" S143_INIT S143_DEFAULT_STEP,
         "缺少 *CONDUCTIVITY"},
        {"s143_noinitial.inp", S143_MESH S143_MAT S143_DEFAULT_STEP,
         "初始温度"},
        {"s143_timereset.inp", S143_BASE "*STEP\n*HEAT TRANSFER,"
         "TIME RESET\n.01,1.\n*BOUNDARY\nFIX,11,11,5.\n*END STEP\n",
         "TIME RESET"},
        {"s143_radiate.inp", S143_BASE "*STEP\n*HEAT TRANSFER\n.01,1.\n"
         "*BOUNDARY\nFIX,11,11,5.\n*RADIATE\n1,R1,-12.,1.\n*END STEP\n",
         "RADIATE"},
        {"s143_network.inp", S143_BASE "*STEP\n*HEAT TRANSFER\n.01,1.\n"
         "*THERMAL NETWORK\n*END STEP\n", "尚未支持"},
        {"s143_shell.inp", S143_SHELL_MESH S143_INIT "*STEP\n*HEAT TRANSFER\n"
         ".01,1.\n*END STEP\n", "仅支持三维实体"},
        {"s143_dflux2d.inp", S143_FULL_MAT "*STEP\n*HEAT TRANSFER\n.01,1.\n"
         "*BOUNDARY\nN1,11,11,0.\n*DFLUX\n1,S1,-10.\n*END STEP\n",
         "仅支持三维实体"},
        {"s143_film2d.inp", S143_FULL_MAT "*STEP\n*HEAT TRANSFER\n.01,1.\n"
         "*BOUNDARY\nN1,11,11,0.\n*FILM\n1,F1,-12.,10.\n*END STEP\n",
         "仅支持三维实体"},
        {"s143_densrad.inp", S143_MESH "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n"
         "50.\n*DENSITY\n7800.,20.\n7000.,100.\n*SPECIFIC HEAT\n446.\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n" S143_INIT
         S143_DEFAULT_STEP, "温度相关"},
        {"s143_useramp.inp", S143_MESH "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
         S143_MAT S143_INIT S143_STEP "*BOUNDARY\nFIX,11,11,5.\n*END STEP\n",
         "AMPLITUDE"},
        {"s143_ampbad.inp", S143_BASE "*STEP,AMPLITUDE=FOO\n*HEAT TRANSFER\n"
         ".01,1.\n*BOUNDARY\nFIX,11,11,5.\n*END STEP\n", "RAMP"},
        {"s143_ampstatic.inp", S143_STATIC_MESH "*STEP,AMPLITUDE=RAMP\n*STATIC\n"
         "*BOUNDARY\nFIX,1,3,0.\n*END STEP\n", "仅支持"},
        {"s143_nodefile.inp", S143_BASE S143_STEP "*BOUNDARY\nFIX,11,11,5.\n"
         "*NODE FILE\nNT\n*END STEP\n", "*NODE FILE"},
        {"s143_elfile.inp", S143_BASE S143_STEP "*BOUNDARY\nFIX,11,11,5.\n"
         "*EL FILE\nS\n*END STEP\n", "*EL FILE"},
        {"s143_twostep.inp", S143_BASE S143_STEP "*BOUNDARY\nFIX,11,11,5.\n"
         "*END STEP\n*STEP\n*HEAT TRANSFER\n.01,1.\n*BOUNDARY\nFIX,11,11,5.\n"
         "*END STEP\n", "第二个分析步"}
    };
    size_t i;
    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text, cases[i].token);
    }
}
