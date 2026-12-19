#include "test_core_common.h"

/*
 * 阶段138 稳态热传导关键字解析正例及错误边界测试。
 */
#define S138_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=NLEFT\n1,4,5,8\n"                                             \
    "*ELSET,ELSET=EONE\n1\n"                                                  \
    "*SURFACE,NAME=SUR1\n1,S1\n"
#define S138_MAT                                                              \
    "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.,0.\n"                              \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S138_BASE S138_MESH S138_MAT
#define S138_STEP "*STEP,INC=100\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
#define S138_END "*END STEP\n"
#define S138_FIX "*BOUNDARY\nNLEFT,11,11,0.\n"

/* 统计热集中热流数组中指定节点的累加值。 */
static int s138_cflux_value(const CcxAnalysisSpec *spec, ccx_int node,
                            double *value)
{
    ccx_int i;

    for (i = 0; i < spec->thermal_cflux_count; ++i) {
        if (spec->thermal_cfluxes[i].node_index == node) {
            *value = spec->thermal_cfluxes[i].value;
            return 1;
        }
    }
    return 0;
}

/* 检查导热、物理常数、热边界/载荷和输出请求的正例解析与数据保存。 */
void test_stage138_heat_parser_positive(void)
{
    static const char *const text =
        S138_BASE
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*PHYSICAL CONSTANTS,NEWTON GRAVITY=6.7,ABSOLUTE ZERO=-273.15,"
        "STEFAN BOLTZMANN=5.669E-8\n"
        S138_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\n1,11,11,2.\n"
        "*DFLUX\n1,S1,-100.\nEONE,S2,-50.\nSUR1,S,-25.\n"
        "*CFLUX\n1,0,10.\n1,11,5.\n2,0,-4.\nNLEFT,0,2.\n"
        "*FILM\n1,F1,-12.,10.\nEALL,F2,-5.,0.\n"
        "*NODE PRINT,NSET=NALL\nNT,RFL\n"
        "*EL PRINT,ELSET=EALL\nHFL\n" S138_END;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double value = 0.0;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage138_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].conductivity_defined == 1 &&
              fabs(model.materials[0].conductivity - 50.0) < 1e-12,
          "*CONDUCTIVITY 应保存 k=50 常值导热系数");
    CHECK(model.newton_gravity_defined == 1 &&
              fabs(model.newton_gravity - 6.7) < 1e-12 &&
              model.absolute_zero_defined == 1 &&
              fabs(model.absolute_zero + 273.15) < 1e-12 &&
              model.stefan_boltzmann_defined == 1 &&
              fabs(model.stefan_boltzmann - 5.669e-8) < 1e-20,
          "*PHYSICAL CONSTANTS 应同时保存三种常数");
    CHECK(spec.has_heat == 1 && spec.heat_steady_state == 1 &&
              fabs(spec.heat_initial_increment - 1.0) < 1e-12 &&
              fabs(spec.heat_time_period - 1.0) < 1e-12 &&
              fabs(spec.step_time - 1.0) < 1e-12,
          "*HEAT TRANSFER,STEADY STATE 应保存增量/步时间标志");
    CHECK(spec.thermal_boundary_count == 4 && model.constraint_count == 0,
          "热温度边界应独立保存且不污染机械位移约束");
    CHECK(spec.thermal_boundaries[0].node_index == 0 &&
              fabs(spec.thermal_boundaries[0].value - 2.0) < 1e-12,
          "同一节点后定义温度应覆盖先前值");
    CHECK(spec.thermal_dflux_count == 3 &&
              spec.thermal_dfluxes[0].element_index == 0 &&
              spec.thermal_dfluxes[0].face == 1 &&
              fabs(spec.thermal_dfluxes[0].value + 100.0) < 1e-12 &&
              spec.thermal_dfluxes[1].face == 2 &&
              spec.thermal_dfluxes[2].face == 1 &&
              fabs(spec.thermal_dfluxes[2].value + 25.0) < 1e-12,
          "DFLUX 应展开单元、单元集与表面标签 S");
    CHECK(s138_cflux_value(&spec, 0, &value) && fabs(value - 17.0) < 1e-12,
          "CFLUX 多行与节点集目标应累加");
    CHECK(s138_cflux_value(&spec, 1, &value) && fabs(value + 4.0) < 1e-12 &&
              s138_cflux_value(&spec, 3, &value) &&
              fabs(value - 2.0) < 1e-12,
          "CFLUX 节点集目标应展开到各节点");
    CHECK(spec.thermal_film_count == 2 &&
              spec.thermal_films[0].face == 1 &&
              fabs(spec.thermal_films[0].sink_temperature + 12.0) < 1e-12 &&
              fabs(spec.thermal_films[0].coefficient - 10.0) < 1e-12 &&
              spec.thermal_films[1].face == 2 &&
              fabs(spec.thermal_films[1].coefficient) < 1e-12,
          "FILM 应展开单元/单元集并允许零膜系数");
    CHECK(spec.node_print_nt == 1 && spec.node_print_rfl == 1 &&
              spec.el_print_hfl == 1 &&
              strcmp(spec.node_print_nset, "NALL") == 0 &&
              strcmp(spec.el_print_elset, "EALL") == 0,
          "热输出应保存 NT/RFL/HFL 与集合过滤");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case(
        "stage138_isotropic.inp",
        S138_MESH "*MATERIAL,NAME=EL\n*CONDUCTIVITY,TYPE=ISO\n50.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        S138_STEP S138_FIX S138_END, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].conductivity_defined == 1 &&
              fabs(model.materials[0].conductivity - 50.0) < 1e-12,
          "TYPE=ISO 各向同性导热应解析成功");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case(
        "stage138_opnew2.inp",
        S138_BASE
        "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=-273.15,STEFAN BOLTZMANN=5.669E-8\n"
        S138_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\n*BOUNDARY,OP=NEW\n1,11,11,3.\n"
        S138_END, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.thermal_boundary_count == 1 &&
              spec.thermal_boundaries[0].node_index == 0 &&
              fabs(spec.thermal_boundaries[0].value - 3.0) < 1e-12,
          "*BOUNDARY,OP=NEW 应清空热边界并保留新值");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查全部热分析关键字与模型组合的错误边界均明确拒绝。 */
void test_stage138_heat_parser_errors(void)
{
    typedef struct S138ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S138ErrorCase;
    static const S138ErrorCase cases[] = {
        {"s138_cond_after_step.inp",
         S138_MESH "*MATERIAL,NAME=EL\n*STEP\n*CONDUCTIVITY\n50.,0.\n"
         "*STATIC\n*END STEP\n",
         "必须位于所有 *STEP 之前"},
        {"s138_cond_no_material.inp",
         S138_MESH "*CONDUCTIVITY\n50.,0.\n" S138_MAT,
         "*MATERIAL"},
        {"s138_cond_dup.inp",
         S138_BASE "*MATERIAL,NAME=E2\n*CONDUCTIVITY\n50.,0.\n"
         "*CONDUCTIVITY\n40.,0.\n", "重复定义"},
        {"s138_cond_type.inp",
         S138_MESH "*MATERIAL,NAME=E2\n*CONDUCTIVITY,TYPE=ORTHO\n50.,0.\n",
         "TYPE=ORTHO"},
        {"s138_cond_opt.inp",
         S138_MESH "*MATERIAL,NAME=E2\n*CONDUCTIVITY,FOO=1\n50.,0.\n",
         "不支持选项"},
        {"s138_cond_fields.inp",
         S138_MESH "*MATERIAL,NAME=E2\n*CONDUCTIVITY\n50.,0.,1.\n",
         "一个或两个字段"},
        {"s138_cond_text.inp",
         S138_MESH "*MATERIAL,NAME=E2\n*CONDUCTIVITY\nabc,0.\n",
         "正的有限数"},
        {"s138_cond_zero.inp",
         S138_MESH "*MATERIAL,NAME=E2\n*CONDUCTIVITY\n0.,0.\n",
         "正的有限数"},
        {"s138_cond_temp.inp",
         S138_MESH "*MATERIAL,NAME=E2\n*CONDUCTIVITY\n50.,nan\n",
         "有限数"},
        {"s138_cond_multi.inp",
         S138_MESH "*MATERIAL,NAME=E2\n*CONDUCTIVITY\n50.,0.\n40.,100.\n",
         "温度相关"},
        {"s138_cond_missing.inp",
         S138_MESH "*MATERIAL,NAME=E2\n*CONDUCTIVITY\n",
         "需要且只能有一行数据"},
        {"s138_heat_outside.inp",
         S138_BASE "*HEAT TRANSFER,STEADY STATE\n1.,1.\n",
         "必须位于未结束的 *STEP 内"},
        {"s138_heat_transient.inp",
         S138_BASE "*STEP\n*HEAT TRANSFER\n1.,1.\n" S138_FIX S138_END,
         "SPECIFIC HEAT"},
        {"s138_heat_timereset.inp",
         S138_BASE "*STEP\n*HEAT TRANSFER,STEADY STATE,TIME RESET\n1.,1.\n"
         S138_FIX S138_END, "TIME RESET"},
        {"s138_heat_freq.inp",
         S138_BASE "*STEP\n*HEAT TRANSFER,FREQUENCY\n1\n" S138_END,
         "FREQUENCY"},
        {"s138_heat_dup.inp",
         S138_BASE S138_STEP "*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
         S138_FIX S138_END, "重复定义"},
        {"s138_heat_missing.inp",
         S138_BASE "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.,1.,0.5,0.1\n"
         S138_FIX S138_END, "最大增量不能小于最小增量"},
        {"s138_heat_badinc.inp",
         S138_BASE "*STEP\n*HEAT TRANSFER,STEADY STATE\n0.,1.\n"
         S138_FIX S138_END, "正的有限数"},
        {"s138_heat_incgtper.inp",
         S138_BASE "*STEP\n*HEAT TRANSFER,STEADY STATE\n2.,1.\n"
         S138_FIX S138_END, "不能大于"},
        {"s138_heat_fields.inp",
         S138_BASE "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.\n"
         S138_FIX S138_END, "2 到 4"},
        {"s138_heat_static.inp",
         S138_BASE "*STEP\n*STATIC\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
         S138_FIX S138_END, "同一分析步"},
        {"s138_heat_then_static.inp",
         S138_BASE S138_STEP "*STATIC\n" S138_FIX S138_END,
         "重复定义"},
        {"s138_heat_twostep.inp",
         S138_BASE S138_STEP S138_FIX S138_END "*STEP\n*HEAT TRANSFER,"
         "STEADY STATE\n1.,1.\n" S138_FIX S138_END, "第二个分析步"},
        {"s138_boundary_mech11.inp",
         S138_BASE "*STEP\n*STATIC\n*BOUNDARY\nNLEFT,11,11,0.\n*END STEP\n",
         "1 到 6"},
        {"s138_boundary_heatdof1.inp",
         S138_BASE S138_STEP "*BOUNDARY\nNLEFT,1,1,0.\n" S138_END,
         "仅支持自由度 11"},
        {"s138_boundary_heat_range.inp",
         S138_BASE S138_STEP "*BOUNDARY\nNLEFT,11,12,0.\n" S138_END,
         "起止自由度"},
        {"s138_boundary_heat_amp.inp",
         S138_BASE "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n" S138_STEP
         "*BOUNDARY,AMPLITUDE=A1\nNLEFT,11,11,0.\n" S138_END,
         "AMPLITUDE"},
        {"s138_boundary_heat_nset.inp",
         S138_BASE S138_STEP "*BOUNDARY\nNONE,11,11,0.\n" S138_END,
         "不存在的节点集合"},
        {"s138_boundary_heat_text.inp",
         S138_BASE S138_STEP "*BOUNDARY\nNLEFT,11,11,abc\n" S138_END,
         "无效"},
        {"s138_dflux_outside.inp",
         S138_BASE "*DFLUX\n1,S1,-100.\n", "*HEAT TRANSFER"},
        {"s138_dflux_amp.inp",
         S138_BASE "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n" S138_STEP
         "*DFLUX,AMPLITUDE=A1\n1,S1,-100.\n" S138_FIX S138_END,
         "AMPLITUDE"},
        {"s138_dflux_opt.inp",
         S138_BASE S138_STEP "*DFLUX,OP=NEW\n1,S1,-100.\n" S138_FIX S138_END,
         "不支持选项"},
        {"s138_dflux_fields.inp",
         S138_BASE S138_STEP "*DFLUX\n1,S1\n" S138_FIX S138_END,
         "三个字段"},
        {"s138_dflux_text.inp",
         S138_BASE S138_STEP "*DFLUX\n1,S1,nan\n" S138_FIX S138_END,
         "有限数"},
        {"s138_dflux_elem.inp",
         S138_BASE S138_STEP "*DFLUX\n99,S1,-100.\n" S138_FIX S138_END,
         "不存在的单元"},
        {"s138_dflux_elset.inp",
         S138_BASE S138_STEP "*DFLUX\nNOPE,S1,-100.\n" S138_FIX S138_END,
         "不存在的单元集合"},
        {"s138_dflux_label.inp",
         S138_BASE S138_STEP "*DFLUX\n1,X1,-100.\n" S138_FIX S138_END,
         "不支持的面标签"},
        {"s138_dflux_face.inp",
         S138_BASE S138_STEP "*DFLUX\n1,S7,-100.\n" S138_FIX S138_END,
         "面编号超出"},
        {"s138_dflux_surface.inp",
         S138_BASE S138_STEP "*DFLUX\nNOPE,S,-100.\n" S138_FIX S138_END,
         "不存在的表面"},
        {"s138_cflux_outside.inp",
         S138_BASE "*CFLUX\n1,0,10.\n", "*HEAT TRANSFER"},
        {"s138_cflux_dof.inp",
         S138_BASE S138_STEP "*CFLUX\n1,1,10.\n" S138_FIX S138_END,
         "自由度仅支持 0 或 11"},
        {"s138_cflux_node.inp",
         S138_BASE S138_STEP "*CFLUX\n99,0,10.\n" S138_FIX S138_END,
         "不存在的节点"},
        {"s138_cflux_set.inp",
         S138_BASE S138_STEP "*CFLUX\nNOPE,0,10.\n" S138_FIX S138_END,
         "不存在的节点集合"},
        {"s138_cflux_fields.inp",
         S138_BASE S138_STEP "*CFLUX\n1,0\n" S138_FIX S138_END,
         "三个字段"},
        {"s138_cflux_text.inp",
         S138_BASE S138_STEP "*CFLUX\n1,0,inf\n" S138_FIX S138_END,
         "有限数"},
        {"s138_film_outside.inp",
         S138_BASE "*FILM\n1,F1,-12.,10.\n", "*HEAT TRANSFER"},
        {"s138_film_negative.inp",
         S138_BASE S138_STEP "*FILM\n1,F1,-12.,-1.\n" S138_FIX S138_END,
         "非负有限数"},
        {"s138_film_text.inp",
         S138_BASE S138_STEP "*FILM\n1,F1,nan,10.\n" S138_FIX S138_END,
         "有限数"},
        {"s138_film_label.inp",
         S138_BASE S138_STEP "*FILM\n1,F,-12.,10.\n" S138_FIX S138_END,
         "F1..F9"},
        {"s138_film_elem.inp",
         S138_BASE S138_STEP "*FILM\n99,F1,-12.,10.\n" S138_FIX S138_END,
         "不存在的单元"},
        {"s138_film_face.inp",
         S138_BASE S138_STEP "*FILM\n1,F7,-12.,10.\n" S138_FIX S138_END,
         "面编号超出"},
        {"s138_film_fields.inp",
         S138_BASE S138_STEP "*FILM\n1,F1,-12.\n" S138_FIX S138_END,
         "四个字段"},
        {"s138_film_amp.inp",
         S138_BASE "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n" S138_STEP
         "*FILM,AMPLITUDE=A1\n1,F1,-12.,10.\n" S138_FIX S138_END, "振幅"},
        {"s138_radiate.inp",
         S138_BASE
         "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=-273.15,"
         "STEFAN BOLTZMANN=5.669E-8\n"
         S138_STEP "*RADIATE\n1,R1,-12.,-1.\n" S138_FIX S138_END,
         "非负有限数"},
        {"s138_specific_heat.inp",
         S138_BASE S138_STEP "*SPECIFIC HEAT\n1.\n" S138_FIX S138_END,
         "必须位于所有 *STEP 之前"},
        {"s138_coupled.inp",
         S138_BASE S138_STEP "*COUPLED TEMPERATURE-DISPLACEMENT\n1.,1.\n"
         S138_FIX S138_END, "尚未支持"},
        {"s138_network.inp",
         S138_BASE S138_STEP "*THERMAL NETWORK\n" S138_FIX S138_END,
         "尚未支持"},
        {"s138_gapheat.inp",
         S138_BASE S138_STEP "*GAP HEAT GENERATION\n" S138_FIX S138_END,
         "尚未支持"},
        {"s138_nodefile.inp",
         S138_BASE S138_STEP "*NODE FILE\nNT\n" S138_FIX S138_END,
         "*NODE FILE"},
        {"s138_elfile.inp",
         S138_BASE S138_STEP "*EL FILE\nS\n" S138_FIX S138_END,
         "*EL FILE"},
        {"s138_node_print_u.inp",
         S138_BASE S138_STEP S138_FIX "*NODE PRINT,NSET=NALL\nNT,U\n"
         S138_END, "仅支持 NT 或 RFL"},
        {"s138_node_print_rfl_mech.inp",
         S138_BASE "*STEP\n*STATIC\n*NODE PRINT,NSET=NALL\nRFL\n*END STEP\n",
         "RFL"},
        {"s138_el_print_hfl_mech.inp",
         S138_BASE "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nHFL\n*END STEP\n",
         "HFL"},
        {"s138_el_print_s_heat.inp",
         S138_BASE S138_STEP S138_FIX "*EL PRINT,ELSET=EALL\nS\n" S138_END,
         "仅支持 HFL"},
        {"s138_no_conductivity.inp",
         S138_MESH "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n" S138_STEP S138_FIX S138_END,
         "缺少 *CONDUCTIVITY"},
        {"s138_no_boundary.inp",
         S138_BASE S138_STEP "*DFLUX\n1,S1,-100.\n" S138_END,
         "缺少温度边界约束"},
        {"s138_c3d8i.inp",
         "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
         "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
         "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
         "*NSET,NSET=NLEFT\n1,4,5,8\n"
         "*MATERIAL,NAME=EL\n*CONDUCTIVITY,TYPE=ORTHO\n50.,0.\n"
         "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
         S138_STEP "*BOUNDARY\nNLEFT,11,11,0.\n" S138_END, "TYPE=ORTHO"},
        {"s138_temperature.inp",
         S138_BASE S138_STEP S138_FIX "*TEMPERATURE\n1,10.\n" S138_END,
         "*TEMPERATURE"},
        {"s138_cload.inp",
         S138_BASE S138_STEP S138_FIX "*CLOAD\n1,1,10.\n" S138_END,
         "*CLOAD"},
        {"s138_abs_dup.inp",
         S138_BASE "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=-273.15\n"
         "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=0.\n", "重复定义"},
        {"s138_stefan_zero.inp",
         S138_BASE "*PHYSICAL CONSTANTS,STEFAN BOLTZMANN=0.\n",
         "正的有限数"},
        {"s138_abs_inf.inp",
         S138_BASE "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=inf\n", "有限数"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text, cases[i].token);
    }
}
