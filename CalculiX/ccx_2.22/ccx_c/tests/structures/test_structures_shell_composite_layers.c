#include "test_structures_common.h"
#include "output.h"

/*
 * 复合壳逐层结果测试：结果点构造、解析膜/弯/热应力、局部/整体转换、
 * DAT/FRD 逐层输出和非复合壳输出保持不变。
 */

/* 在文本文件中查找包含指定子串的行；返回是否找到。 */
static int comp_layer_file_contains(const char *path, const char *needle)
{
    char line[1024];
    FILE *file = fopen(path, "r");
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

/* 读取 .dat 中指定标题块下单元 1 的指定点序号结果行。 */
static int comp_layer_dat_line(const char *path, const char *header,
                               int point_no, char *out, size_t out_size)
{
    char line[1024];
    int active = 0;
    FILE *file = fopen(path, "r");
    if (file == NULL) {
        return 0;
    }
    out[0] = '\0';
    while (fgets(line, sizeof(line), file) != NULL) {
        long long elem = 0;
        int point = 0;
        if (strstr(line, header) != NULL) {
            active = 1;
        } else if (active && sscanf(line, "%lld %d", &elem, &point) == 2 &&
                   elem == 1 && point == point_no) {
            snprintf(out, out_size, "%s", line);
            fclose(file);
            return 1;
        }
    }
    fclose(file);
    return 0;
}

/* 检查不同壳类型的复合壳结果点数、层顺序与厚度 Gauss 点位置。 */
static void comp_layer_points_and_order(void)
{
    CcxElementType types[] = {CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
                              CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R};
    int inplane[] = {1, 4, 4, 3, 9, 4};
    double ts[2] = {0.1, 0.3};
    int ip[2] = {2, 3};
    CcxMaterial m1, m2;
    const CcxMaterial *ms[2] = {&m1, &m2};
    CcxError error;
    double inv = 0.5773502691896258;
    int i;
    init_test_material(&m1, 1000.0, 0.3);
    init_test_material(&m2, 2000.0, 0.25);
    for (i = 0; i < 6; ++i) {
        const CcxElementTypeInfo *info = ccx_element_type_info(types[i]);
        const double (*source)[3] =
            (info->family == CCX_SHAPE_TRI3 || info->family == CCX_SHAPE_TRI6)
                ? tri_unit_coords : quad_unit_coords;
        CcxShellGeometry g;
        CcxSolidPointResult pts[64];
        double u[CCX_MAX_ELEMENT_DOFS] = {0.0};
        int count = 0, status;
        ccx_error_init(&error);
        status = ccx_shell_geometry_init_composite(types[i], source,
                                                   info->node_count, ms, ts,
                                                   ip, 2, &g, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_integration_results(&g, &m1, u, NULL, pts, 64,
                                               &count, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(count == inplane[i] * 4,
                     "复合壳逐层结果点数应按面内点数乘 2 个厚度点乘层数");
        STRUCT_CHECK(pts[0].layer_index == 0 && pts[0].layer_thickness == 0.1 &&
                     pts[count - 1].layer_index == 1 &&
                     pts[count - 1].layer_thickness == 0.3 &&
                     pts[0].weight > 0.0 && isfinite(pts[0].weight),
                     "复合壳层索引、层厚或面积权重不符");
        if (types[i] == CCX_ELEMENT_S4) {
            STRUCT_CHECK(fabs(pts[0].layer_z - (-0.15 - 0.05 * inv)) < 1e-12 &&
                         fabs(pts[4].layer_z - (-0.15 + 0.05 * inv)) < 1e-12 &&
                         fabs(pts[8].layer_z - (0.05 - 0.15 * inv)) < 1e-12 &&
                         fabs(pts[12].layer_z - (0.05 + 0.15 * inv)) < 1e-12 &&
                         fabs(pts[0].natural[0] + inv) < 1e-12 &&
                         fabs(pts[0].natural[1] + inv) < 1e-12 &&
                         fabs(pts[1].natural[0] - inv) < 1e-12 &&
                         fabs(pts[2].natural[1] - inv) < 1e-12 &&
                         fabs(pts[3].natural[0] - inv) < 1e-12 &&
                         fabs(pts[3].natural[1] - inv) < 1e-12,
                         "四边形复合壳层厚度位置或面内点序不符");
        }
    }
    {
        CcxSection sec;
        CcxShellGeometry g;
        CcxSolidPointResult pts[4];
        double u[24] = {0.0};
        int count = 0;
        memset(&sec, 0, sizeof(sec));
        sec.kind = CCX_SECTION_SHELL;
        sec.composite = 1;
        sec.layer_count = 2;
        STRUCT_CHECK(ccx_shell_result_point_count(CCX_ELEMENT_S4R, &sec,
                                                  &count, &error) == CCX_OK &&
                     count == 16, "复合壳 S4R 结果点数应为 16");
        sec.layer_count = 0;
        STRUCT_CHECK(ccx_shell_result_point_count(CCX_ELEMENT_S4, &sec,
                                                  &count, &error) != CCX_OK,
                     "复合壳层数为 0 时应拒绝结果点数计算");
        ccx_error_init(&error);
        STRUCT_REQUIRE(ccx_shell_geometry_init_composite(
                           CCX_ELEMENT_S4, quad_unit_coords, 4, ms, ts, ip,
                           2, &g, &error) == CCX_OK, error.message);
        STRUCT_CHECK(ccx_shell_integration_results(&g, &m1, u, NULL, pts, 4,
                                                   &count, &error) != CCX_OK &&
                     strstr(error.message, "容量") != NULL,
                     "复合壳结果容量不足应明确报错");
    }
}

/* 运行解析膜、弯、热载荷并检查逐层应力应变和厚度积分合力/力矩。 */
static void comp_layer_analytic(void)
{
    static const char *const text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*ORIENTATION,NAME=OR\n0,1,0,-1,0,0\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1e-5\n"
        "*MATERIAL,NAME=M2\n*ELASTIC\n3000.,0.2\n*EXPANSION\n2e-5\n"
        "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.1,,M1\n0.3,,M2,OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxShellGeometry g;
    CcxError error;
    CcxSolidPointResult pts[16];
    double u[24] = {0.0}, temp[4] = {50., 50., 50., 50.};
    double epsx = 0.002, epsy = -0.001, kx = 0.01, ky = -0.02;
    double A[3][3], B[3][3], D[3][3], shear = 0.0, point[3] = {0.5, 0.5, 0.0};
    double en[3] = {0.0}, em[3] = {0.0}, nn[3] = {0.0}, nm[3] = {0.0};
    double xs[4] = {0., 1., 1., 0.}, ys[4] = {0., 0., 1., 1.};
    int count = 0, p, i, j, status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("stage124_analytic.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_REQUIRE(ccx_shell_geometry_build(&model, &model.elements[0],
                                            &model.sections[0], NULL, &g,
                                            &error) == CCX_OK, error.message);
    STRUCT_REQUIRE(ccx_shell_composite_abd(&g, point, A, B, D, &shear,
                                           &error) == CCX_OK, error.message);
    for (i = 0; i < 4; ++i) {
        u[i * 6 + 0] = epsx * xs[i];
        u[i * 6 + 1] = epsy * ys[i];
        u[i * 6 + 3] = -ky * ys[i];
        u[i * 6 + 4] = kx * xs[i];
    }
    status = ccx_shell_integration_results(&g, &model.materials[0], u, NULL,
                                           pts, 16, &count, &error);
    STRUCT_REQUIRE(status == CCX_OK && count == 16, error.message);
    for (p = 0; p < count; ++p) {
        int layer = pts[p].layer_index;
        double E = layer == 0 ? 1000.0 : 3000.0;
        double nu = layer == 0 ? 0.3 : 0.2;
        double d11 = E / (1.0 - nu * nu), d12 = nu * d11;
        double ex = epsx + pts[p].layer_z * kx;
        double ey = epsy + pts[p].layer_z * ky;
        double sx = d11 * ex + d12 * ey, sy = d12 * ex + d11 * ey;
        double w = pts[p].weight * 0.5 * pts[p].layer_thickness;
        STRUCT_CHECK(fabs(pts[p].strain[0] - ex) < 1e-12 &&
                     fabs(pts[p].strain[1] - ey) < 1e-12 &&
                     fabs(pts[p].strain[2]) < 1e-12 &&
                     fabs(pts[p].stress[0] - sx) < 1e-8 &&
                     fabs(pts[p].stress[1] - sy) < 1e-8 &&
                     fabs(pts[p].stress[2]) < 1e-12 &&
                     fabs(pts[p].stress[4]) < 1e-12 &&
                     fabs(pts[p].stress[5]) < 1e-12,
                     "复合壳逐层应变或平面应力解析值不符");
        if (layer == 1) {
            STRUCT_CHECK(fabs(pts[p].local_strain[0] - ey) < 1e-12 &&
                         fabs(pts[p].local_strain[1] - ex) < 1e-12 &&
                         fabs(pts[p].local_stress[0] - sy) < 1e-8 &&
                         fabs(pts[p].local_stress[1] - sx) < 1e-8,
                         "90 度层局部坐标应力应变应交换分量");
        }
        nn[0] += w * pts[p].stress[0];
        nn[1] += w * pts[p].stress[1];
        nm[0] += w * pts[p].layer_z * pts[p].stress[0];
        nm[1] += w * pts[p].layer_z * pts[p].stress[1];
    }
    {
        double eps[3] = {epsx, epsy, 0.0}, kap[3] = {kx, ky, 0.0};
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                en[i] += A[i][j] * eps[j] + B[i][j] * kap[j];
                em[i] += B[i][j] * eps[j] + D[i][j] * kap[j];
            }
        }
    }
    STRUCT_CHECK(fabs(nn[0] - en[0]) < 1e-8 && fabs(nn[1] - en[1]) < 1e-8 &&
                 fabs(nm[0] - em[0]) < 1e-8 && fabs(nm[1] - em[1]) < 1e-8,
                 "逐层应力厚度积分合力/力矩应与 A/B/D 解析值一致");
    memset(u, 0, sizeof(u));
    STRUCT_REQUIRE(ccx_shell_integration_results(&g, &model.materials[0], u,
                                                 temp, pts, 16, &count,
                                                 &error) == CCX_OK,
                   error.message);
    for (p = 0; p < count; ++p) {
        int layer = pts[p].layer_index;
        double E = layer == 0 ? 1000.0 : 3000.0;
        double nu = layer == 0 ? 0.3 : 0.2;
        double alpha = layer == 0 ? 1.0e-5 : 2.0e-5;
        double expect = -E / (1.0 - nu) * alpha * 50.0;
        STRUCT_CHECK(fabs(pts[p].strain[0]) < 1e-12 &&
                     fabs(pts[p].mechanical_strain[0] + alpha * 50.0) < 1e-12 &&
                     fabs(pts[p].stress[0] - expect) < 1e-8 &&
                     fabs(pts[p].stress[1] - expect) < 1e-8,
                     "逐层热载荷约束应力或机械应变解析值不符");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 写出复合壳 DAT/FRD，检查层标识、点序、局部/整体切换与非复合壳拒绝。 */
static void comp_layer_output(void)
{
    static const char *const text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*ORIENTATION,NAME=OR\n0,1,0,-1,0,0\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.1,,M\n0.2,,M,OR\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,2.\n3,3,1.\n"
        "*NODE FILE\nU\n*EL PRINT,ELSET=EALL,GLOBAL=NO\nS,E,ME\n"
        "*EL FILE\nS,E,NOE\n*END STEP\n";
    static const char *const noncomp =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,2.\n"
        "*EL PRINT,ELSET=EALL,GLOBAL=NO\nS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[1024], dat[1100], frd[1100], line[1024];
    double value[6];
    char name[64];
    int status, s;
    status = run_structure_case("stage124_out.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.element_ip_count[0] == 16 &&
                 result.element_ip_layer != NULL &&
                 result.element_ip_layer[0] == 0 &&
                 result.element_ip_layer[8] == 1 &&
                 result.element_local_stress != NULL &&
                 result.element_local_strain != NULL &&
                 result.element_local_mechanical_strain != NULL,
                 "复合壳结果数组应保存 16 个逐层点及层局部结果");
    snprintf(base, sizeof(base), "%s/stage124_out", g_struct_workdir);
    STRUCT_REQUIRE(ccx_output_write_results(&model, &spec, &result, base,
                                            &error) == CCX_OK, error.message);
    snprintf(dat, sizeof(dat), "%s.dat", base);
    snprintf(frd, sizeof(frd), "%s.frd", base);
    STRUCT_CHECK(comp_layer_file_contains(
                     dat, "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz)"),
                 "DAT 应写出逐层应力块");
    STRUCT_REQUIRE(comp_layer_dat_line(dat, "stresses (elem", 1, line,
                                       sizeof(line)),
                   "DAT 应包含单元 1 第 1 点应力行");
    STRUCT_CHECK(strstr(line, "_shell_0000000001") != NULL &&
                 sscanf(line, "%*d %*d %lf %lf %lf %lf %lf %lf %63s",
                        &value[0], &value[1], &value[2], &value[3],
                        &value[4], &value[5], name) == 7 &&
                 fabs(value[0] - result.element_local_stress[0]) < 1e-3,
                 "第 1 层 DAT 行应使用层局部应力与 _shell_ 标识");
    STRUCT_CHECK(comp_layer_dat_line(dat, "stresses (elem", 9, line,
                                     sizeof(line)) &&
                 strstr(line, "OR_shell_0000000001") != NULL &&
                 comp_layer_dat_line(dat, "strains (elem", 9, line,
                                     sizeof(line)) &&
                 strstr(line, "OR_shell_0000000001") != NULL &&
                 comp_layer_dat_line(dat, "mechanical strains (elem", 9,
                                     line, sizeof(line)) &&
                 strstr(line, "OR_shell_0000000001") != NULL,
                 "DAT 应力/应变/机械应变块应按层输出局部结果");
    STRUCT_CHECK(comp_layer_file_contains(frd, " -4  STRESS") &&
                 comp_layer_file_contains(frd, " -4  TOSTRAIN"),
                 "FRD 应写出由逐层结果平均得到的节点应力与应变块");
    {
        double weighted[6] = {0.0}, total = 0.0;
        for (s = 0; s < 16; ++s) {
            double w = s < 8 ? 0.1 : 0.2;
            int c;
            for (c = 0; c < 6; ++c) {
                weighted[c] += w * result.element_stress[s * 6 + c];
            }
            total += w;
        }
        STRUCT_CHECK(fabs(weighted[0] / total - result.nodal_stress[0]) < 1e-9 &&
                     fabs(weighted[1] / total - result.nodal_stress[1]) < 1e-9,
                     "复合壳节点平均应力应为层厚加权平均");
    }
    spec.el_print_global = 1;
    snprintf(base, sizeof(base), "%s/stage124_out_global", g_struct_workdir);
    STRUCT_REQUIRE(ccx_output_write_results(&model, &spec, &result, base,
                                            &error) == CCX_OK, error.message);
    snprintf(dat, sizeof(dat), "%s.dat", base);
    STRUCT_CHECK(comp_layer_dat_line(dat, "stresses (elem", 9, line,
                                     sizeof(line)) &&
                 strstr(line, "_shell_") == NULL &&
                 sscanf(line, "%*d %*d %lf %lf", &value[0], &value[1]) == 2 &&
                 fabs(value[0] - result.element_stress[8 * 6]) < 1e-3,
                 "GLOBAL=YES 应输出整体应力且不带层标识");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    status = run_structure_case("stage124_noncomp_local.inp", noncomp,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.element_ip_count[0] == 4 &&
                 result.element_ip_layer == NULL,
                 "非复合壳应保持单一面内积分点布局");
    snprintf(base, sizeof(base), "%s/stage124_noncomp_local", g_struct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "GLOBAL=NO") != NULL,
                 "非复合壳显式 GLOBAL=NO 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 运行复合壳逐层结果测试。 */
void test_shell_composite_layers(void)
{
    comp_layer_points_and_order();
    comp_layer_analytic();
    comp_layer_output();
}
