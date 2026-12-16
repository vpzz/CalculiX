#include "test_nlgeom_common.h"

/*
 * 构造 CPS8R/CPE8R 两单元条带网格并追加分析文本。
 * buffer、size：输出缓冲区与容量；type：单元类型名；tail：网格后的文本。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int plane8r_nl_build(char *buffer, size_t size, const char *type,
                            const char *tail)
{
    int length = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "9,2,0,0\n10,2,1,0\n11,1.5,0,0\n12,2,0.5,0\n13,1.5,1,0\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n%s",
        type, tail);
    return length > 0 && (size_t)length < size;
}

/*
 * 检查 CPS8R/CPE8R 的几何非线性超弹性小载荷与等效线弹性一致性，
 * 以及小应变 J2 塑性路径的收敛和积分点塑性应变。
 * 无参数、无返回值；检查结果计入 nlgeom 测试计数。
 */
void test_plane8r_nlgeom_and_plastic(void)
{
    static const char *const names[2] = {"CPS8R", "CPE8R"};
    static const char *const bottom_set =
        "*NSET,NSET=BOT\n1,5,2,11,9\n";
    static const char *const hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    static const char *const hyper_rest =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\nBOT,1,2\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n4,2,1.0e-4\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E\n"
        "*END STEP\n";
    static const char *const plastic_tail =
        "*NSET,NSET=LEFT\n1,4,8\n*NSET,NSET=BOT\n1,5,2,11,9\n"
        "*NSET,NSET=RIGHT\n9,10,12\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.02\n"
        "*STEP\n*STATIC,DIRECT\n0.1,1.,0.1,0.1\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*END STEP\n";
    int t;

    for (t = 0; t < 2; ++t) {
        char text[4096];
        char linear_text[4096];
        char material[256];
        char hyper_tail[1024];
        char linear_tail[1024];
        CcxModel hyper_model;
        CcxModel linear_model;
        CcxAnalysisSpec hyper_spec;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult hyper_result;
        CcxStaticResult linear_result;
        CcxError error;
        double young = 0.0;
        double poisson = 0.0;
        double scale;
        double difference;
        size_t dof_count;
        int status;

        snprintf(hyper_tail, sizeof(hyper_tail), "%s%s%s", bottom_set,
                 hyper_material, hyper_rest);
        NL_REQUIRE(plane8r_nl_build(text, sizeof(text), names[t],
                                    hyper_tail),
                   "构造二维超弹性条带输入失败");
        status = run_nl_case("nl_plane8r_hyper.inp", text, &hyper_model,
                             &hyper_spec, &hyper_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(hyper_result.is_nonlinear == 1 &&
                     hyper_result.element_ip_count[0] == 4,
                 "CPS8R/CPE8R 超弹性应为 2x2 四点非线性积分");
        NL_REQUIRE(nl_test_hyperelastic_moduli(&hyper_model.materials[0],
                                                &young, &poisson,
                                                &error) == CCX_OK,
                   error.message);
        snprintf(material, sizeof(material),
                 "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                 poisson);
        {
            static const char *const linear_step_rest =
                "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
                "*BOUNDARY\nBOT,1,2\n"
                "*STEP\n*STATIC\n*CLOAD\n4,2,1.0e-4\n"
                "*NODE PRINT,NSET=NALL\nU,RF\n"
                "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";

            snprintf(linear_tail, sizeof(linear_tail), "%s%s%s",
                     bottom_set, material, linear_step_rest);
        }
        NL_REQUIRE(plane8r_nl_build(linear_text, sizeof(linear_text),
                                    names[t], linear_tail),
                   "构造二维等效线弹性条带输入失败");
        status = run_nl_case("nl_plane8r_linear.inp", linear_text,
                             &linear_model, &linear_spec, &linear_result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        dof_count = (size_t)hyper_model.node_count * 3;
        scale = fmax(array_max_abs_value(linear_result.displacements,
                                         dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.displacements, hyper_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "CPS8R/CPE8R 超弹性小载荷位移应与等效线弹性一致");
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&hyper_result);
        ccx_analysis_spec_free(&hyper_spec);
        ccx_model_free(&hyper_model);

        NL_REQUIRE(plane8r_nl_build(text, sizeof(text), names[t],
                                    plastic_tail),
                   "构造二维塑性条带输入失败");
        status = run_nl_case("nl_plane8r_plastic.inp", text, &hyper_model,
                             &hyper_spec, &hyper_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(hyper_result.is_material_nonlinear == 1 &&
                     hyper_result.element_ip_count[0] == 4 &&
                     hyper_result.max_free_residual < 1.0e-5,
                 "CPS8R/CPE8R 塑性应使用 2x2 四点积分并收敛");
        {
            int point;
            int ip_total = (int)hyper_result.element_ip_offset[2];

            for (point = 0; point < ip_total; ++point) {
                const double *stress =
                    &hyper_result.element_stress[(size_t)point * 6];
                NL_CHECK(hyper_result.element_equivalent_plastic_strain[
                             (size_t)point] > 0.0 &&
                             stress[0] > 200.0,
                         "CPS8R/CPE8R 塑性积分点应产生塑性应变和硬化应力");
            }
        }
        ccx_static_result_free(&hyper_result);
        ccx_analysis_spec_free(&hyper_spec);
        ccx_model_free(&hyper_model);
    }
}
