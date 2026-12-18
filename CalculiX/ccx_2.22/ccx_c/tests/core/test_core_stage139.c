#include "test_core_common.h"

/*
 * 阶段139 稳态热传导扩展解析测试：*RADIATE、*SPECIFIC HEAT、单字段
 * *CONDUCTIVITY、无数据行 *HEAT TRANSFER、*STEP,NLGEOM 与二维/轴对称目标。
 */
#define S139_CUBE_MESH                                                        \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"                                \
    "13,0,0,3\n14,1,0,3\n15,1,1,3\n16,0,1,3\n"                                \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"                          \
    "*ELSET,ELSET=EONE\n1\n"                                                  \
    "*NSET,NSET=FIX\n1,4,5,8,9,12,13,16\n"                                    \
    "*SURFACE,NAME=SUR1\n1,S1\n"
#define S139_PHYS                                                             \
    "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=-273.15,STEFAN BOLTZMANN=5.669E-8\n"
#define S139_MAT                                                              \
    "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n*SPECIFIC HEAT\n446.\n"           \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S139_END "*END STEP\n"

/*
 * 构造二维轴对称 CAX4 测试网格与求解所需文本前缀。
 * 节点 1(1,0)、2(2,0)、3(2,1)、4(1,1)，材料含四项热学/密度属性。
 */
#define S139_CAX4_MESH                                                        \
    "*NODE,NSET=NALL\n1,1.,0.\n2,2.,0.\n3,2.,1.\n4,1.,1.\n"                  \
    "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"                              \
    "*NSET,NSET=N1\n1,4\n*NSET,NSET=N2\n2,3\n"                               \
    "*MATERIAL,NAME=EL\n*DENSITY\n7800.\n*CONDUCTIVITY\n50.\n"               \
    "*SPECIFIC HEAT\n446.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n"

/* 检查 *RADIATE 多目标展开、单字段材料卡、无数据行热步与 NLGEOM 组合。 */
void test_stage139_heat_parser_positive(void)
{
    static const char *const radiate_text =
        S139_CUBE_MESH
        "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n*SPECIFIC HEAT\n446.,20.\n"
        "*DENSITY\n7800.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        S139_PHYS
        "*STEP,INC=100\n*HEAT TRANSFER,STEADY STATE\n"
        "*BOUNDARY\nFIX,11,11,0.\n"
        "*DFLUX\n1,S1,-10.\n*FILM\n1,F1,-12.,10.\n"
        "*RADIATE\n1,R1,-12.,1.\nEALL,R2,-5.,0.8\n2,R3,-3.,0.2\n"
        "*NODE PRINT,NSET=NALL\nNT,RFL\n*EL PRINT,ELSET=EALL\nHFL\n"
        S139_END;
    static const char *const cax_text =
        S139_CAX4_MESH
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*STEP,NLGEOM\n*HEAT TRANSFER,STEADY STATE\n"
        "*BOUNDARY\nN1,11,11,0.\nN2,11,11,100.\n"
        "*EL PRINT,ELSET=EALL\nHFL\n" S139_END;
    static const char *const static_nlgeom_text =
        "*NODE,NSET=NALL\n1,1.,0.\n2,2.,0.\n3,2.,1.\n4,1.,1.\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=N1\n1,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n"
        "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\nN1,1,1,0.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage139_radiate.inp", radiate_text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].conductivity_defined == 1 &&
              fabs(model.materials[0].conductivity - 50.0) < 1e-12 &&
              model.materials[0].specific_heat_defined == 1 &&
              fabs(model.materials[0].specific_heat - 446.0) < 1e-12 &&
              fabs(model.materials[0].density - 7800.0) < 1e-12,
          "单字段 *CONDUCTIVITY 与 *SPECIFIC HEAT 应保存常值");
    CHECK(spec.has_heat == 1 && spec.heat_steady_state == 1 &&
              spec.nlgeom == 0 &&
              fabs(spec.heat_initial_increment - 1.0) < 1e-12 &&
              fabs(spec.heat_time_period - 1.0) < 1e-12 &&
              fabs(spec.step_time - 1.0) < 1e-12,
          "无数据行 *HEAT TRANSFER 应使用默认单位时间与增量");
    CHECK(spec.thermal_radiate_count == 4 &&
              spec.thermal_radiates[0].element_index == 0 &&
              spec.thermal_radiates[0].face == 1 &&
              fabs(spec.thermal_radiates[0].sink_temperature + 12.0) < 1e-12 &&
              fabs(spec.thermal_radiates[0].emissivity - 1.0) < 1e-12,
          "*RADIATE 单元 R1 应保存环境温度与发射率");
    CHECK(spec.thermal_radiates[1].element_index == 0 &&
              spec.thermal_radiates[1].face == 2 &&
              spec.thermal_radiates[2].element_index == 1 &&
              spec.thermal_radiates[2].face == 2 &&
              fabs(spec.thermal_radiates[2].emissivity - 0.8) < 1e-12 &&
              spec.thermal_radiates[3].element_index == 1 &&
              spec.thermal_radiates[3].face == 3 &&
              fabs(spec.thermal_radiates[3].sink_temperature + 3.0) < 1e-12 &&
              fabs(spec.thermal_radiates[3].emissivity - 0.2) < 1e-12,
          "ELSET 与多行 *RADIATE 应逐目标展开累加");
    CHECK(spec.thermal_dflux_count == 1 && spec.thermal_film_count == 1 &&
              spec.thermal_boundary_count == 8,
          "*RADIATE 应与 DFLUX、FILM 与温度边界共存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage139_cax.inp", cax_text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_heat == 1 && spec.heat_steady_state == 1 &&
              spec.nlgeom == 1 &&
              fabs(spec.step_time - 1.0) < 1e-12,
          "*STEP,NLGEOM 与无数据行稳态热步应解析成功并保存步时间 1");
    CHECK(model.materials[0].specific_heat_defined == 1 &&
              fabs(model.materials[0].specific_heat - 446.0) < 1e-12 &&
              fabs(model.materials[0].density - 7800.0) < 1e-12 &&
              spec.thermal_boundary_count == 4,
          "CAX 模型应保存 *SPECIFIC HEAT、*DENSITY 与自由度 11 边界");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage139_static_nlgeom.inp",
                             static_nlgeom_text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_static == 1 && spec.nlgeom == 1 && spec.has_heat == 0,
          "机械 *STEP,NLGEOM 静力步应保持既有解析行为");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 *RADIATE 与二维热扩展的解析错误边界。 */
void test_stage139_heat_parser_errors(void)
{
    typedef struct S139ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S139ErrorCase;
    static const S139ErrorCase cases[] = {
        {"s139_rad_outside.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*RADIATE\n1,R1,-12.,1.\n", "只能在未结束的 *HEAT TRANSFER"},
        {"s139_rad_mech.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*STATIC\n*RADIATE\n1,R1,-12.,1.\n" S139_END,
         "只能在未结束的 *HEAT TRANSFER"},
        {"s139_rad_elem.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n99,R1,-12.,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "不存在的单元"},
        {"s139_rad_elset.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\nNOPE,R1,-12.,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "不存在的单元集合"},
        {"s139_rad_surface.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\nSUR1,R1,-12.,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "暂不支持表面名目标"},
        {"s139_rad_label.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n1,R,-12.,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "R1..R9"},
        {"s139_rad_face.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n1,R7,-12.,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "面编号超出"},
        {"s139_rad_fields.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n1,R1,-12.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "四个字段"},
        {"s139_rad_sink.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n1,R1,nan,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "有限数"},
        {"s139_rad_neg.inp",
         S139_CUBE_MESH S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n1,R1,-12.,-1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "非负有限数"},
        {"s139_rad_amp.inp",
         S139_CUBE_MESH
         "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n" S139_MAT S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n"
         "*RADIATE,AMPLITUDE=A1\n1,R1,-12.,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END,
         "暂不支持 *RADIATE 的选项"},
        {"s139_rad_nophys.inp",
         S139_CUBE_MESH S139_MAT
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n1,R1,-12.,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "PHYSICAL CONSTANTS"},
        {"s139_rad_noabs.inp",
         S139_CUBE_MESH S139_MAT
         "*PHYSICAL CONSTANTS,STEFAN BOLTZMANN=5.669E-8\n"
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n1,R1,-12.,1.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "PHYSICAL CONSTANTS"},
        {"s139_rad_2d.inp",
         S139_CAX4_MESH S139_PHYS
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*RADIATE\n1,R1,-12.,1.\n"
         "*BOUNDARY\nN1,11,11,0.\n" S139_END, "仅支持三维实体单元"},
        {"s139_dflux_2d.inp",
         S139_CAX4_MESH
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*DFLUX\n1,S1,-10.\n"
         "*BOUNDARY\nN1,11,11,0.\n" S139_END, "仅支持三维实体单元"},
        {"s139_film_2d.inp",
         S139_CAX4_MESH
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*FILM\n1,F1,-12.,10.\n"
         "*BOUNDARY\nN1,11,11,0.\n" S139_END, "仅支持三维实体单元"},
        {"s139_sh_nomat.inp",
         S139_CUBE_MESH "*SPECIFIC HEAT\n446.\n" S139_MAT,
         "必须位于 *MATERIAL"},
        {"s139_sh_step.inp",
         S139_CUBE_MESH S139_MAT
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n*SPECIFIC HEAT\n446.\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "必须位于所有 *STEP 之前"},
        {"s139_sh_dup.inp",
         S139_CUBE_MESH
         "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n*SPECIFIC HEAT\n446.\n"
         "*SPECIFIC HEAT\n400.\n", "重复定义"},
        {"s139_sh_neg.inp",
         S139_CUBE_MESH
         "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n*SPECIFIC HEAT\n-1.\n",
         "正的有限数"},
        {"s139_sh_multi.inp",
         S139_CUBE_MESH
         "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n*SPECIFIC HEAT\n"
         "446.,20.\n400.,100.\n", "温度相关"},
        {"s139_sh_fields.inp",
         S139_CUBE_MESH
         "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n*SPECIFIC HEAT\n"
         "446.,20.,1.\n", "一个或两个字段"},
        {"s139_sh_opt.inp",
         S139_CUBE_MESH
         "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n*SPECIFIC HEAT,FOO=1\n"
         "446.\n", "不支持选项"},
        {"s139_cond_3.inp",
         S139_CUBE_MESH
         "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.,0.,1.\n",
         "一个或两个字段"},
        {"s139_heat_5.inp",
         S139_CUBE_MESH S139_MAT
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.,1.,0.1,0.2,0.3\n"
         "*BOUNDARY\nFIX,11,11,0.\n" S139_END, "2 到 4"},
        {"s139_heat_trans_2d.inp",
         S139_CAX4_MESH "*STEP\n*HEAT TRANSFER\n1.,1.\n"
         "*BOUNDARY\nN1,11,11,0.\n" S139_END, "STEADY STATE"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text,
                             cases[i].token);
    }
}
