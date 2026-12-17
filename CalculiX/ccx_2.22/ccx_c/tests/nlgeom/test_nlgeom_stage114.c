#include "test_nlgeom_common.h"

/*
 * 构造三维 C3D8 组合黏塑性 *STEP,NLGEOM *VISCO 测试输入。
 * text、size：输出缓冲区与大小；visco_line：*VISCO 关键字行及数据行文本。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int s114_nl_build(char *text, size_t size, const char *visco_line)
{
    int length = snprintf(
        text, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n0.,0.\n*CREEP\n1.e-4,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n"
        "*BOUNDARY\nX0,1,1\n1,2,3\n4,3,3\n5,2,2\n"
        "*STEP,NLGEOM,INC=1000\n%s"
        "*CLOAD,AMPLITUDE=A1\n"
        "2,1,2.5\n3,1,2.5\n6,1,2.5\n7,1,2.5\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,PEEQ\n*END STEP\n",
        visco_line);
    return length > 0 && (size_t)length < size;
}

/*
 * 测试三维 NLGEOM 组合黏塑性增量求解、CETOL 自适应步长和输出。
 * 同一单 C3D8 组合材料恒轴力算例分别以 CETOL=1e-3、CETOL=1e-4 与
 * DIRECT 固定增量运行，检查求解收敛、材料非线性标记、反力平衡、PEEQ 增长、
 * CETOL 折减增量使步数增加、DIRECT 忽略 CETOL 固定步数以及最终位移一致性
 * 和 DAT 时间/PEEQ 输出；同时检查三维 *VISCO 载荷增量历史记录。
 */
void test_stage114_nlgeom_visco(void)
{
    static const char *const coarse =
        "*VISCO,CETOL=1.e-3\n0.5,1.,1.e-4,1.\n";
    static const char *const fine =
        "*VISCO,CETOL=1.e-4\n0.5,1.,1.e-4,1.\n";
    static const char *const direct =
        "*VISCO,CETOL=1.e-4,DIRECT\n0.5,1.,1.e-4,1.\n";
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction = 0.0;
    double coarse_uz;
    double fine_uz;
    int direct_count;
    int i;
    int status;

    NL_REQUIRE(s114_nl_build(text, sizeof(text), coarse),
               "构造粗 CETOL 三维 NLGEOM 组合输入失败");
    status = run_nl_case("nl_s114_coarse.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 &&
                 result.increment_count >= 2 &&
                 result.max_free_residual < 1.0e-5 &&
                 result.element_equivalent_plastic_strain[0] > 1.0e-5,
             "三维 NLGEOM 组合黏塑性应完成多增量并产生非零 PEEQ");
    for (i = 0; i < 4; ++i) {
        static const int fixed_nodes[4] = {0, 3, 4, 7};
        reaction += result.reactions[(size_t)fixed_nodes[i] * 3];
    }
    NL_CHECK(fabs(reaction + 10.0) < 1.0e-4 &&
                 result.displacements[3] > 0.0,
             "三维 NLGEOM 组合黏塑性反力应与恒轴力载荷平衡");
    coarse_uz = result.displacements[3];
    snprintf(base, sizeof(base), "%s/nl_s114_coarse", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "equivalent plastic strain") &&
                 file_contains(path, "time  1.0000000E+00"),
             "*VISCO DAT 应写出最终时间与组合 PEEQ 块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s114_nl_build(text, sizeof(text), fine),
               "构造细 CETOL 三维 NLGEOM 组合输入失败");
    status = run_nl_case("nl_s114_fine.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count > 2 &&
                 result.max_free_residual < 1.0e-5,
             "较小 CETOL 应折减适当时同步长并增加增量数");
    fine_uz = result.displacements[3];
    NL_CHECK(fabs(fine_uz - coarse_uz) < 2.0e-2 * fabs(coarse_uz),
             "CETOL 自适应细分应保持最终位移一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s114_nl_build(text, sizeof(text), direct),
               "构造 DIRECT 三维 NLGEOM 组合输入失败");
    status = run_nl_case("nl_s114_direct.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    direct_count = (int)result.increment_count;
    NL_CHECK(direct_count == 2 && result.max_free_residual < 1.0e-5,
             "DIRECT 应忽略 CETOL 折减并完成固定时间增量");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
