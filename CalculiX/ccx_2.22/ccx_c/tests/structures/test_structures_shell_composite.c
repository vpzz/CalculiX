#include "test_structures_common.h"
#include "output.h"
/* 复合层合壳 *SHELL SECTION,COMPOSITE 的解析、A/B/D、等价、方向、热载荷与回归测试。 */
static const char *const comp_mesh = "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n";
static const char *const comp_iso =
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.0\n*EXPANSION\n1e-5\n";
static const char *const comp_ortho =
    "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
    "2000.,400.,1000.,300.,250.,1500.,300.,250.,350.\n";
static const char *const or90 = "*ORIENTATION,NAME=OR\n0,1,0,-1,0,0\n";
/* 拼接网壳、方向、材料、截面和载荷步为完整输入；返回是否成功。 */
static int comp_text(char *text, size_t size, const char *mat,
                     const char *ori, const char *sec, const char *step)
{
    int n = snprintf(text, size, "%s%s%s%s%s", comp_mesh, ori ? ori : "",
                     mat, sec, step ? step : "");
    return n > 0 && (size_t)n < size;
}
/* 检查给定复合壳输入解析失败且错误消息包含 needle。 */
static int comp_fail(const char *name, const char *mat, const char *ori,
                     const char *sec, const char *needle)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    if (!comp_text(text, sizeof(text), mat, ori, sec,
                   "*STEP\n*STATIC\n*END STEP\n")) {
        return 0;
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case(name, text, &model, &spec, &error);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status != CCX_OK && strstr(error.message, needle) != NULL;
}
/* 解析一个输入并构造第一个单元的壳几何。 */
static int comp_geom(const char *name, const char *text, CcxModel *model,
                     CcxAnalysisSpec *spec, CcxShellGeometry *geometry,
                     CcxError *error)
{
    int status;
    const CcxElement *e;
    const CcxSection *s;
    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    status = parse_structure_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    e = &model->elements[0];
    s = &model->sections[e->section_index];
    return ccx_shell_geometry_build(model, e, s, NULL, geometry, error);
}
/* 解析正反例与层数据保存检查。 */
static void comp_parse_checks(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    STRUCT_REQUIRE(comp_text(text, sizeof(text), comp_iso,
                             "*ORIENTATION,NAME=DIR\n1,0,0,0,1,0\n",
                             "*SHELL SECTION,ELSET=EALL,COMPOSITE\n"
                             "0.1,,EL\n0.2,3,EL,DIR\n",
                             "*STEP\n*STATIC\n*END STEP\n"),
                   "复合壳输入构造失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("comp_parse.inp", text, &model, &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.section_count == 1 && model.sections[0].composite &&
                     model.sections[0].layer_count == 2 &&
                     fabs(model.sections[0].area - 0.3) < 1.0e-12 &&
                     model.sections[0].layers[0].integration_points == 0 &&
                     model.sections[0].layers[1].integration_points == 3 &&
                     model.sections[0].layers[1].orientation_index >= 0,
                 "复合壳层数据、总厚度或方向保存错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_CHECK(comp_fail("c_mat.inp", comp_iso, NULL, "*SHELL SECTION,ELSET=EALL,COMPOSITE,MATERIAL=EL\n0.1,,EL\n", "互斥"), "COMPOSITE 与 MATERIAL 应互斥");
    STRUCT_CHECK(comp_fail("c_off.inp", comp_iso, NULL, "*SHELL SECTION,ELSET=EALL,COMPOSITE,OFFSET=0.5\n0.1,,EL\n", "OFFSET"), "复合壳 OFFSET 应报错");
    STRUCT_CHECK(comp_fail("c_mat2.inp", comp_iso, NULL, "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.1,,NOPE\n", "不存在的材料"), "未知层材料应报错");
    STRUCT_CHECK(comp_fail("c_ori.inp", comp_iso, NULL, "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.1,,EL,NOPE\n", "不存在的材料方向"), "未知层方向应报错");
    STRUCT_CHECK(comp_fail("c_t.inp", comp_iso, NULL, "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.0,,EL\n", "厚度"), "零层厚度应报错");
    STRUCT_CHECK(comp_fail("c_n.inp", comp_iso, NULL, "*SHELL SECTION,ELSET=EALL,COMPOSITE\n", "至少需要一层"), "空复合壳截面应报错");
}
/* 检验两层各向同性层合 A/B/D 与热内力解析值。 */
static void comp_abd_checks(void)
{
    static const double coords[4][3] = {{0,0,0},{1,0,0},{1,1,0},{0,1,0}};
    CcxMaterial m1, m2;
    const CcxMaterial *ms[2];
    double ts[2] = {0.1, 0.2};
    int ip[2] = {0, 0};
    double pt[3] = {0.5, 0.5, 0.0};
    CcxShellGeometry g;
    CcxError e;
    double A[3][3], B[3][3], D[3][3], N[3], M[3], sh = 0.0;
    double t1 = 0.1, t2 = 0.2, T = 0.3, z1 = -0.1, z2 = 0.05;
    double d1, d2, g1, g2, n0, dt = 60.0;
    int status;
    init_test_material(&m1, 1000.0, 0.3);
    init_test_material(&m2, 2000.0, 0.25);
    m1.density = 2.0; m1.density_defined = 1;
    m2.density = 3.0; m2.density_defined = 1;
    m1.expansion = 1e-5; m1.expansion_defined = 1;
    m2.expansion = 2e-5; m2.expansion_defined = 1;
    ms[0] = &m1; ms[1] = &m2;
    ccx_error_init(&e);
    status = ccx_shell_geometry_init_composite(CCX_ELEMENT_S4, coords, 4, ms,
                                               ts, ip, 2, &g, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    status = ccx_shell_composite_abd(&g, pt, A, B, D, &sh, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    d1 = m1.young / (1.0 - m1.poisson * m1.poisson);
    d2 = m2.young / (1.0 - m2.poisson * m2.poisson);
    g1 = m1.young / (2.0 * (1.0 + m1.poisson));
    g2 = m2.young / (2.0 * (1.0 + m2.poisson));
    STRUCT_CHECK(fabs(A[0][0] - (d1 * t1 + d2 * t2)) < 1e-9 && fabs(A[0][1] - (m1.poisson * d1 * t1 + m2.poisson * d2 * t2)) < 1e-9 && fabs(A[2][2] - (g1 * t1 + g2 * t2)) < 1e-9 && fabs(B[0][0] - (d1 * t1 * z1 + d2 * t2 * z2)) < 1e-9 && fabs(D[0][0] - (d1 * (t1*t1*t1/12.0 + t1*z1*z1) + d2 * (t2*t2*t2/12.0 + t2*z2*z2))) < 1e-9 && fabs(sh - (g1 * t1 + g2 * t2) / T) < 1e-9, "复合壳层合 A/B/D 或等效剪切模量解析值不符");
    status = ccx_shell_composite_thermal_resultants(&g, pt, dt, N, M, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    n0 = m1.young / (1.0 - m1.poisson) * m1.expansion * dt * t1 +
         m2.young / (1.0 - m2.poisson) * m2.expansion * dt * t2;
    STRUCT_CHECK(fabs(N[0] - n0) < 1e-8 && fabs(N[1] - n0) < 1e-8 && fabs(M[0] - (m1.young / (1.0 - m1.poisson) * m1.expansion * dt * t1 * z1 + m2.young / (1.0 - m2.poisson) * m2.expansion * dt * t2 * z2)) < 1e-8, "复合壳层合热内力 N/M 解析值不符");
}
/* 检验正交材料层方向 90 度与对称层合 B=0。 */
static void comp_orientation_checks(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxShellGeometry g;
    CcxError e;
    double pt[3] = {0.5, 0.5, 0.0}, A[3][3], B[3][3], D[3][3], sh = 0.0;
    double dxx0 = 2000.0 - 300.0 * 300.0 / 1500.0;
    double dyy0 = 1000.0 - 250.0 * 250.0 / 1500.0;
    double dxy0 = 400.0 - 300.0 * 250.0 / 1500.0;
    int status;
    STRUCT_REQUIRE(comp_text(text, sizeof(text), comp_ortho, or90,
                             "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.1,,EL,OR\n",
                             "*STEP\n*STATIC\n*END STEP\n"),
                   "方向复合壳输入构造失败");
    status = comp_geom("c_ori90.inp", text, &model, &spec, &g, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    status = ccx_shell_composite_abd(&g, pt, A, B, D, &sh, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    STRUCT_CHECK(fabs(A[0][0] - 0.1 * dyy0) < 1e-9 && fabs(A[1][1] - 0.1 * dxx0) < 1e-9 && fabs(A[0][1] - 0.1 * dxy0) < 1e-9 && fabs(B[0][0]) < 1e-10, "90 度层方向应交换层平面应力刚度且单层 B=0");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 检验均质多层与同厚度单层刚度/质量/压力/重力/热载荷等价。 */
static void comp_equivalent_modules(void)
{
    char text[8192];
    CcxModel ms, mm;
    CcxAnalysisSpec ss, sm;
    CcxShellGeometry gs, gm;
    CcxError e;
    double ks[24 * 24], km[24 * 24], mus[24 * 24], mum[24 * 24];
    double fs[24], fm[24], temp[4] = {10, 10, 10, 10}, acc[3] = {9.8, 0, 0};
    int status;
    STRUCT_REQUIRE(comp_text(text, sizeof(text), comp_iso, NULL,
                             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n",
                             "*STEP\n*STATIC\n*END STEP\n"), "单层输入失败");
    status = comp_geom("c_eq1.inp", text, &ms, &ss, &gs, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    STRUCT_REQUIRE(comp_text(text, sizeof(text), comp_iso, NULL,
                             "*SHELL SECTION,ELSET=EALL,COMPOSITE\n"
                             "0.05,,EL\n0.05,,EL\n",
                             "*STEP\n*STATIC\n*END STEP\n"), "多层输入失败");
    status = comp_geom("c_eq2.inp", text, &mm, &sm, &gm, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    STRUCT_REQUIRE(ccx_shell_stiffness(&gs, &ms.materials[0], ks, &e) == CCX_OK &&
                   ccx_shell_stiffness(&gm, &mm.materials[0], km, &e) == CCX_OK &&
                   ccx_shell_mass(&gs, &ms.materials[0], mus, &e) == CCX_OK &&
                   ccx_shell_mass(&gm, &mm.materials[0], mum, &e) == CCX_OK,
                   e.message);
    STRUCT_CHECK(max_array_difference(ks, km, 576) < 1e-10 && max_array_difference(mus, mum, 576) < 1e-10, "均质多层复合壳刚度或质量应与同厚度单层等价");
    memset(fs, 0, sizeof(fs)); memset(fm, 0, sizeof(fm));
    status = ccx_shell_pressure_load(&gs, 2.0, fs, &e);
    if (status == CCX_OK) status = ccx_shell_pressure_load(&gm, 2.0, fm, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    STRUCT_CHECK(max_array_difference(fs, fm, 24) < 1e-12, "复合壳压力不等价");
    memset(fs, 0, sizeof(fs)); memset(fm, 0, sizeof(fm));
    status = ccx_shell_gravity_load(&gs, 2.0, acc, fs, &e);
    if (status == CCX_OK) status = ccx_shell_gravity_load(&gm, 2.0, acc, fm, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    STRUCT_CHECK(max_array_difference(fs, fm, 24) < 1e-12, "复合壳重力不等价");
    memset(fs, 0, sizeof(fs)); memset(fm, 0, sizeof(fm));
    status = ccx_shell_thermal_load(&gs, &ms.materials[0], temp, fs, &e);
    if (status == CCX_OK) status = ccx_shell_thermal_load(&gm, &mm.materials[0], temp, fm, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    STRUCT_CHECK(max_array_difference(fs, fm, 24) < 1e-12, "复合壳热载荷不等价");
    ccx_analysis_spec_free(&ss); ccx_analysis_spec_free(&sm);
    ccx_model_free(&ms); ccx_model_free(&mm);
}
/* 比较单层壳与单层复合壳的静力位移/应力/输出与模态特征值。 */
static void comp_single_layer_overall(void)
{
    char st[8192], ct[8192], base[512];
    CcxModel ms, mc;
    CcxAnalysisSpec ss, sc;
    CcxStaticResult rs, rc;
    CcxEigenResult es, ec;
    CcxError e;
    const char *step = "*BOUNDARY\n1,1,6\n4,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                       "3,1,2.\n3,3,1.\n*NODE PRINT,NSET=NALL\nU\n"
                       "*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    const char *secs = "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n";
    const char *secc = "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.1,,EL\n";
    FILE *file;
    int status, i;
    STRUCT_REQUIRE(comp_text(st, sizeof(st), comp_iso, NULL, secs, step) &&
                   comp_text(ct, sizeof(ct), comp_iso, NULL, secc, step),
                   "单层等价输入失败");
    status = run_structure_case("c_s1.inp", st, &ms, &ss, &rs, &e);
    if (status == CCX_OK) status = run_structure_case("c_c1.inp", ct, &mc, &sc, &rc, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    STRUCT_CHECK(max_array_difference(rs.displacements, rc.displacements, 12) < 1e-12 && max_array_difference(rs.nodal_stress, rc.nodal_stress, 24) < 1e-8 && isfinite(rc.nodal_strain[0]) && isfinite(rc.nodal_stress[0]), "单层复合壳静力结果应与单层壳一致");
    snprintf(base, sizeof(base), "%s/c_comp_out", g_struct_workdir);
    STRUCT_REQUIRE(ccx_output_write_results(&mc, &sc, &rc, base, &e) == CCX_OK,
                   e.message);
    snprintf(base, sizeof(base), "%s/c_comp_out.dat", g_struct_workdir);
    file = fopen(base, "r");
    STRUCT_REQUIRE(file != NULL, "复合壳 DAT 输出未生成");
    fclose(file);
    ccx_static_result_free(&rs); ccx_static_result_free(&rc);
    ccx_analysis_spec_free(&ss); ccx_analysis_spec_free(&sc);
    ccx_model_free(&ms); ccx_model_free(&mc);
    STRUCT_REQUIRE(comp_text(st, sizeof(st), comp_iso, NULL, secs,
                             "*BOUNDARY\n1,1,6\n4,1,6\n*STEP\n*FREQUENCY\n3\n*END STEP\n") &&
                   comp_text(ct, sizeof(ct), comp_iso, NULL, secc,
                             "*BOUNDARY\n1,1,6\n4,1,6\n*STEP\n*FREQUENCY\n3\n*END STEP\n"),
                   "模态输入失败");
    ccx_error_init(&e); ccx_model_init(&ms); ccx_analysis_spec_init(&ss);
    ccx_eigen_result_init(&es);
    status = parse_structure_case("c_s1e.inp", st, &ms, &ss, &e);
    if (status == CCX_OK) status = ccx_analyze_eigen(&ms, &ss, &es, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    ccx_error_init(&e); ccx_model_init(&mc); ccx_analysis_spec_init(&sc);
    ccx_eigen_result_init(&ec);
    status = parse_structure_case("c_c1e.inp", ct, &mc, &sc, &e);
    if (status == CCX_OK) status = ccx_analyze_eigen(&mc, &sc, &ec, &e);
    STRUCT_REQUIRE(status == CCX_OK, e.message);
    STRUCT_CHECK(es.mode_count == 3 && ec.mode_count == 3, "复合壳模态阶数不符");
    for (i = 0; i < 3 && i < ec.mode_count; ++i) {
        STRUCT_CHECK(fabs(es.eigenvalues[i] - ec.eigenvalues[i]) <= 1e-10 * fabs(es.eigenvalues[i]) + 1e-12, "单层复合壳模态特征值应与单层壳一致");
    }
    ccx_eigen_result_free(&es); ccx_eigen_result_free(&ec);
    ccx_analysis_spec_free(&ss); ccx_analysis_spec_free(&sc);
    ccx_model_free(&ms); ccx_model_free(&mc);
}
/* 检验多层复合壳自由热膨胀与全约束热应力解析值。 */
static void comp_thermal_overall(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *sec = "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.05,,EL\n0.05,,EL\n";
    double eps = 1e-5 * 50.0, sxx = -1000.0 / 0.7 * eps;
    int status;
    STRUCT_REQUIRE(comp_text(text, sizeof(text), comp_iso, NULL, sec,
                             "*BOUNDARY\n1,1,6\n2,2,6\n4,3,3\n*STEP\n*STATIC\n"
                             "*TEMPERATURE\nNALL,50.\n*END STEP\n"),
                   "自由热膨胀输入失败");
    status = run_structure_case("c_tf.inp", text, &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - eps) < 1e-10 && fabs(result.displacements[10] - eps) < 1e-10 && fabs(result.nodal_stress[0]) < 1e-7, "多层复合壳自由热膨胀解析值不符");
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(comp_text(text, sizeof(text), comp_iso, NULL, sec,
                             "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                             "*TEMPERATURE\nNALL,50.\n*END STEP\n"),
                   "约束热应力输入失败");
    status = run_structure_case("c_tc.inp", text, &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.nodal_stress[0] - sxx) < 1e-6 && fabs(result.nodal_stress[1] - sxx) < 1e-6, "多层复合壳全约束热应力解析值不符");
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 运行复合层合壳测试。 */
void test_shell_composite(void)
{
    comp_parse_checks();
    comp_abd_checks();
    comp_orientation_checks();
    comp_equivalent_modules();
    comp_single_layer_overall();
    comp_thermal_overall();
}
