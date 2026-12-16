#include "test_structures_common.h"
#include "output.h"

/*
 * 检查文本文件中是否包含指定子串。
 * path：文件路径；needle：待查找子串。返回值：包含返回 1，否则返回 0。
 */
static int stage107_file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            fclose(file);
            return 1;
        }
    }
    fclose(file);
    return 0;
}

/*
 * 检查壳、复合壳、节点厚度偏移壳、薄膜、梁和桁架的静力积分点能量密度、
 * 单元内能/体积以及节点平均能量；并检查非线性桁架能量与不支持单元的报错。
 * 无参数、无返回值；检查结果计入 structures 测试计数。
 */
static void test_stage107_shell_beam_truss_energy(void)
{
    static const char *const shell_axial =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
        "2,1,1,0.01\n3,1,1,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS,ENER,ELSE,EVOL\n"
        "*EL FILE\nENER\n*END STEP\n";
    static const char *const shell_shear =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.25\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n3,2,6\n4,2,6\n"
        "3,1,1,0.01\n4,1,1,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nENER,ELSE,EVOL\n*END STEP\n";
    static const char *const shell_nodal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.2\n3,0.3\n4,0.4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS,OFFSET=0.5\n"
        "0.25\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
        "2,1,1,0.01\n3,1,1,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nENER,ELSE,EVOL\n*END STEP\n";
    static const char *const shell_composite =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.1,2,M\n0.2,2,M\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
        "2,1,1,0.01\n3,1,1,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nENER,ELSE,EVOL\n*END STEP\n";
    static const char *const membrane_axial =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\n1,1,3\n4,1,3\n2,2,3\n3,2,3\n"
        "2,1,1,0.01\n3,1,1,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS,ENER,ELSE,EVOL\n"
        "*END STEP\n";
    static const char *const membrane_shear =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.25\n"
        "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n3,2,3\n4,2,3\n"
        "3,1,1,0.01\n4,1,1,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nENER,ELSE,EVOL\n*END STEP\n";
    static const char *const beam_axial =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n2,2,6\n2,1,1,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS,E,ENER,ELSE,EVOL\n"
        "*END STEP\n";
    static const char *const beam_bending =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n2,3,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,10.\n"
        "*EL PRINT,ELSET=EALL\nS,E,ENER,ELSE,EVOL\n*END STEP\n";
    static const char *const truss_axial =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.01\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n2,1,1,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS,E,ENER,ELSE,EVOL\n"
        "*END STEP\n";
    static const char *const truss_nonlinear =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.01\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,5.\n"
        "*EL PRINT,ELSET=EALL\nS,E,ENER,ELSE,EVOL\n"
        "*EL FILE\nENER\n*END STEP\n";
    static const char *const spring_bad =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n"
        "*EL PRINT,ELSET=EALL\nENER\n*END STEP\n";
    static const struct {
        const char *name;
        const char *text;
        double density;
        double volume;
    } cases[] = {
        {"stage107_shell_axial.inp", shell_axial, 0.05, 0.1},
        {"stage107_shell_shear.inp", shell_shear, 0.02, 0.1},
        {"stage107_shell_nodal.inp", shell_nodal, 0.05, 0.25},
        {"stage107_shell_comp.inp", shell_composite, 0.05, 0.3},
        {"stage107_mem_axial.inp", membrane_axial, 0.05, 0.1},
        {"stage107_mem_shear.inp", membrane_shear, 0.02, 0.1},
        {"stage107_beam_axial.inp", beam_axial, 0.05, 0.01},
        {"stage107_beam_bend.inp", beam_bending, 0.0, 0.01},
        {"stage107_truss_axial.inp", truss_axial, 0.05, 0.01}
    };
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    size_t k;
    int status;

    for (k = 0; k < sizeof(cases) / sizeof(cases[0]); ++k) {
        status = run_structure_case(cases[k].name, cases[k].text, &model,
                                    &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_REQUIRE(result.element_energy_density != NULL &&
                       result.element_volume != NULL &&
                       result.nodal_energy_density != NULL,
                       "静力结果应包含能量密度、体积和节点能量数组");
        STRUCT_CHECK(result.element_ip_count[0] > 0 &&
                     fabs(result.element_energy_density[0] -
                          cases[k].density) < 1.0e-9,
                     "积分点能量密度应与 0.5*sigma:epsilon 一致");
        STRUCT_CHECK(fabs(result.element_volume[0] - cases[k].volume) <
                     1.0e-9, "单元参考体积应按几何与厚度/截面积正确积分");
        STRUCT_CHECK(fabs(result.element_internal_energy[0] -
                          cases[k].density * cases[k].volume) < 1.0e-9,
                     "单元内能应等于能量密度乘参考体积");
        STRUCT_CHECK(fabs(result.nodal_energy_density[0] -
                          cases[k].density) < 1.0e-9,
                     "节点平均能量密度应与单元积分点平均一致");
        snprintf(base, sizeof(base), "%s/stage107_case", g_struct_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        STRUCT_CHECK(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        STRUCT_CHECK(stage107_file_contains(
                         dat_path, "internal energy density (elem, integ.pnt.") &&
                     stage107_file_contains(
                         dat_path, "internal energy (element, energy)") &&
                     stage107_file_contains(dat_path,
                                            "volume (element, volume)"),
                     "DAT 应写出 ENER/ELSE/EVOL 块");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_structure_case("stage107_truss_nl.inp", truss_nonlinear,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.element_volume[0] - 0.01) < 1.0e-12,
                 "非线性桁架参考体积应为 L*A");
    STRUCT_CHECK(result.element_internal_energy[0] > 0.0 &&
                 fabs(result.element_internal_energy[0] -
                      result.element_energy_density[0] * 0.01) < 1.0e-12,
                 "非线性桁架内能应等于积分点能量密度乘参考体积");
    STRUCT_CHECK(fabs(result.nodal_energy_density[0] -
                      result.element_energy_density[0]) < 1.0e-12,
                 "非线性桁架节点能量应等于单元积分点能量密度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("stage107_spring_bad.inp", spring_bad,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/stage107_spring_bad",
             g_struct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    STRUCT_CHECK(status != CCX_OK &&
                 strstr(error.message, "无法获得") != NULL,
                 "无法获得能量/体积的单元请求输出应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行阶段107壳/薄膜/梁/桁架静力能量测试。
 * 无参数、无返回值。
 */
void test_stage107_structures_energy(void)
{
    test_stage107_shell_beam_truss_energy();
}
