#include "test_nlgeom_common.h"

/*
 * 构造壳单元几何非线性温度测试输入。
 * buffer、size：输出缓冲区和容量；type：S3/S4/S4R/S6/S8/S8R；
 * constrained：1 表示固定全部节点平动，0 表示允许自由面内膨胀的约束；
 * temperature_dependent：1 使用温度相关 *ELASTIC 与 *EXPANSION 数据。
 * 返回值：成功返回 1，缓冲区不足或未知类型返回 0。
 */
int build_shell_temperature_input(char *buffer, size_t size,
                                         const char *type, int constrained,
                                         int temperature_dependent)
{
    double coords[8][2];
    size_t used = 0;
    int node_count = shell_temperature_coordinates(type, coords);
    int i;
    const char *boundary;
    int free_triangle = (strcmp(type, "S3") == 0 ||
                         strcmp(type, "S6") == 0) ? 1 : 0;

    if (node_count <= 0) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,%.17g,0\n",
                           i + 1, coords[i][0], coords[i][1])) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=EALL\n1", type)) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, ",%d", i + 1)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used, "\n%s",
                       temperature_dependent
                           ? "*MATERIAL,NAME=EL\n*ELASTIC\n"
                             "1000.,0.3,0.\n200.,0.3,100.\n"
                             "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
                           : "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                             "*EXPANSION\n1.e-5\n")) {
        return 0;
    }
    boundary = constrained
                   ? "NALL,1,3\n"
                   : (free_triangle
                          ? "1,1,2\n2,2,2\n3,1,1\nNALL,3,6\n"
                          : "1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n");
    return append_format(buffer, size, &used,
                         "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
                         "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                         "*BOUNDARY\n%s"
                         "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                         "*NODE PRINT,NSET=NALL\nU\nRF\n"
                         "*EL PRINT,ELSET=EALL\nS\n*END STEP\n",
                         boundary);
}

/*
 * 调用二维实体单元内部非线性内力/切线接口，检查切线对称性、中心差分
 * 一致性和总拉格朗日能量共轭关系 f·u=2W。
 * name：测试输入文件名；mesh：网格文本；section：截面厚度行文本；
 * u_local：单元局部节点位移；expected_strain：均质变形的 Green-Lagrange
 * 应变六分量；deformation：均质变形的 3x3 变形梯度；volume：参考构型体积
 * （含厚度或 2*pi*r 测度）。
 * 无返回值；检查结果直接累计到测试计数。
 */
void check_2d_nlgeom_internal_tangent(const char *name,
                                             const char *mesh,
                                             const char *section,
                                             const double *u_local,
                                             const double *expected_strain,
                                             const double deformation[3][3],
                                             double volume)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double f[CCX_MAX_ELEMENT_DOFS];
    double k[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double f_plus[CCX_MAX_ELEMENT_DOFS];
    double f_minus[CCX_MAX_ELEMENT_DOFS];
    double perturbed[CCX_MAX_ELEMENT_DOFS];
    double d_matrix[6][6];
    double stress_second[6];
    double cauchy_green_derivative[6];
    double energy_derivative;
    double lambda;
    double shear;
    double max_stiffness = 0.0;
    double dot = 0.0;
    double step = 1.0e-7;
    CcxSolidPointResult points[27];
    int point_count = 0;
    int dof_count;
    int i;
    int j;
    int status;

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             mesh, section);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case(name, text, &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    cache.symmetrize_tangent = 0;
    dof_count = cache.local_dof_count;
    NL_REQUIRE(dof_count <= CCX_MAX_ELEMENT_DOFS, "二维单元自由度数超限");
    status = nl_solid_internal(&cache, u_local, f, k, points, &point_count,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    {
        const CcxQuadratureRule *rule = ccx_solid_quadrature(cache.element->type);
        NL_CHECK(rule != NULL && point_count == rule->point_count,
                 "二维大变形积分点数量应与积分规则一致");
    }
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = fabs(k[i * dof_count + j]);
            if (value > max_stiffness) {
                max_stiffness = value;
            }
        }
    }
    for (i = 0; i < dof_count; ++i) {
        for (j = i + 1; j < dof_count; ++j) {
            NL_CHECK(fabs(k[i * dof_count + j] -
                          k[j * dof_count + i]) <=
                         1.0e-8 * fmax(1.0, max_stiffness),
                     "二维大变形切线刚度应保持对称");
        }
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local, (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] += step;
        status = nl_solid_internal(&cache, perturbed, f_plus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memcpy(perturbed, u_local, (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = nl_solid_internal(&cache, perturbed, f_minus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double derivative =
                (f_plus[i] - f_minus[i]) / (2.0 * step);
            NL_CHECK(fabs(derivative - k[i * dof_count + j]) <=
                         1.0e-3 * fmax(1.0, max_stiffness),
                     "二维大变形切线应与内力中心差分一致");
        }
    }
    lambda = 1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 0.6));
    shear = 1000.0 / (2.0 * 1.3);
    memset(d_matrix, 0, sizeof(d_matrix));
    d_matrix[0][0] = lambda + 2.0 * shear;
    d_matrix[0][1] = lambda;
    d_matrix[0][2] = lambda;
    d_matrix[1][0] = lambda;
    d_matrix[1][1] = lambda + 2.0 * shear;
    d_matrix[1][2] = lambda;
    d_matrix[2][0] = lambda;
    d_matrix[2][1] = lambda;
    d_matrix[2][2] = lambda + 2.0 * shear;
    d_matrix[3][3] = shear;
    d_matrix[4][4] = shear;
    d_matrix[5][5] = shear;
    for (i = 0; i < 6; ++i) {
        stress_second[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            stress_second[i] += d_matrix[i][j] * expected_strain[j];
        }
    }
    {
        double h_matrix[3][3];
        double dc[3][3];
        int a;
        int b;
        int k;

        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                h_matrix[a][b] = deformation[a][b] - ((a == b) ? 1.0 : 0.0);
            }
        }
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                dc[a][b] = 0.0;
                for (k = 0; k < 3; ++k) {
                    dc[a][b] += h_matrix[k][a] * deformation[k][b] +
                                deformation[k][a] * h_matrix[k][b];
                }
            }
        }
        cauchy_green_derivative[0] = 0.5 * dc[0][0];
        cauchy_green_derivative[1] = 0.5 * dc[1][1];
        cauchy_green_derivative[2] = 0.5 * dc[2][2];
        cauchy_green_derivative[3] = dc[0][1];
        cauchy_green_derivative[4] = dc[0][2];
        cauchy_green_derivative[5] = dc[1][2];
    }
    {
        double deformation_copy[3][3];
        double stress_matrix[3][3];
        double cauchy[3][3];
        double determinant;
        double expected_cauchy[6];
        int point;
        int a;
        int b;
        int c;

        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                deformation_copy[a][b] = deformation[a][b];
            }
        }
        determinant = nl_mat3_det(deformation_copy);
        stress_matrix[0][0] = stress_second[0];
        stress_matrix[1][1] = stress_second[1];
        stress_matrix[2][2] = stress_second[2];
        stress_matrix[0][1] = stress_second[3];
        stress_matrix[1][0] = stress_second[3];
        stress_matrix[0][2] = stress_second[4];
        stress_matrix[2][0] = stress_second[4];
        stress_matrix[1][2] = stress_second[5];
        stress_matrix[2][1] = stress_second[5];
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                cauchy[a][b] = 0.0;
                for (c = 0; c < 3; ++c) {
                    int d;
                    for (d = 0; d < 3; ++d) {
                        cauchy[a][b] += deformation[a][c] *
                                        stress_matrix[c][d] *
                                        deformation[b][d];
                    }
                }
                cauchy[a][b] /= determinant;
            }
        }
        expected_cauchy[0] = cauchy[0][0];
        expected_cauchy[1] = cauchy[1][1];
        expected_cauchy[2] = cauchy[2][2];
        expected_cauchy[3] = cauchy[0][1];
        expected_cauchy[4] = cauchy[0][2];
        expected_cauchy[5] = cauchy[1][2];
        for (point = 0; point < point_count; ++point) {
            for (i = 0; i < 6; ++i) {
                NL_CHECK(fabs(points[point].strain[i] -
                              expected_strain[i]) <=
                             1.0e-9 * fmax(1.0, fabs(expected_strain[i])),
                         "二维大变形积分点 Green-Lagrange 应变应与解析变形一致");
                NL_CHECK(fabs(points[point].stress[i] -
                              expected_cauchy[i]) <=
                             1.0e-9 * fmax(1.0, fabs(expected_cauchy[i])),
                         "二维大变形积分点 Cauchy 应力应为 F*S*F^T/J");
            }
        }
    }
    energy_derivative = 0.0;
    for (i = 0; i < 6; ++i) {
        energy_derivative += stress_second[i] *
                             cauchy_green_derivative[i] * volume;
    }
    for (j = 0; j < dof_count; ++j) {
        dot += f[j] * u_local[j];
    }
    NL_CHECK(fabs(dot - energy_derivative) <=
                 1.0e-7 * fmax(1.0, fabs(energy_derivative)),
             "二维大变形内力虚功 f·u 应等于 StVK 应变能沿比例路径导数");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造轴对称 CAX4 厚壁圆筒几何非线性输入：r∈[1,2]、z∈[0,1]，径向
 * 均分为 radial_count 个单元，轴向单层，内壁受参考构型死压力。
 * buffer、size：输出缓冲区及大小；radial_count：径向单元数；pressure：内压。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
int build_2d_axisym_cylinder_input(char *buffer, size_t size,
                                          int radial_count,
                                          double pressure)
{
    size_t used = 0;
    int iz;
    int ir;
    int element;
    int outer_bottom;
    int outer_top;

    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (iz = 0; iz < 2; ++iz) {
        for (ir = 0; ir <= radial_count; ++ir) {
            int node = iz * (radial_count + 1) + ir + 1;
            double radius = 1.0 + (double)ir / (double)radial_count;
            if (!append_format(buffer, size, &used, "%d,%.10f,%.10f\n",
                               node, radius, (double)iz)) {
                return 0;
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=CAX4,ELSET=E\n")) {
        return 0;
    }
    element = 1;
    for (ir = 0; ir < radial_count; ++ir) {
        int bottom_inner = ir + 1;
        int bottom_outer = ir + 2;
        int top_inner = (radial_count + 1) + ir + 1;
        int top_outer = (radial_count + 1) + ir + 2;

        if (!append_format(buffer, size, &used, "%d,%d,%d,%d,%d\n",
                           element, bottom_inner, bottom_outer, top_outer,
                           top_inner)) {
            return 0;
        }
        ++element;
    }
    outer_bottom = radial_count + 1;
    outer_top = 2 * (radial_count + 1);
    return append_format(
        buffer, size, &used,
        "*ELSET,ELSET=EIN\n1\n"
        "*NSET,NSET=OUTER\n%d,%d\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\nOUTER,1,1\n1,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
        "*DLOAD\nEIN,P4,%.10f\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
        outer_bottom, outer_top, pressure);
}

/*
 * 构造轴对称 CAX4R 或 CAX8R 均质变形测试输入：矩形环 r∈[1,2]、z∈[0,1]，
 * 所有节点按 u_r=a*r、u_z=b*z 规定位移，仅保留一个内部节点自由以检验求解。
 * buffer、size：输出缓冲区及大小；element_type：单元类型名；radial_stretch、
 * axial_stretch：径向与轴向伸长。返回值：成功返回 1，类型无效或缓冲区不足
 * 返回 0。
 */
int build_2d_axisym_patch_input(char *buffer, size_t size,
                                       const char *element_type,
                                       double radial_stretch,
                                       double axial_stretch)
{
    CcxElementType type;
    size_t used = 0;
    double a = radial_stretch - 1.0;
    double b = axial_stretch - 1.0;
    int quadratic;
    int ir;
    int iz;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    quadratic = (type == CCX_ELEMENT_CAX8R);
    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    if (!quadratic) {
        for (iz = 0; iz <= 2; ++iz) {
            for (ir = 0; ir <= 2; ++ir) {
                int node = iz * 3 + ir + 1;
                double r = 1.0 + 0.5 * (double)ir;
                double z = 0.5 * (double)iz;
                if (!append_format(buffer, size, &used,
                                   "%d,%.17g,%.17g\n", node, r, z)) {
                    return 0;
                }
            }
        }
    } else {
        for (ir = 0; ir <= 4; ++ir) {
            if (!append_format(buffer, size, &used, "%d,%.17g,0\n",
                               ir + 1, 1.0 + 0.25 * (double)ir)) {
                return 0;
            }
        }
        for (ir = 0; ir <= 4; ir += 2) {
            if (!append_format(buffer, size, &used, "%d,%.17g,0.5\n",
                               6 + ir / 2, 1.0 + 0.25 * (double)ir)) {
                return 0;
            }
        }
        for (ir = 0; ir <= 4; ++ir) {
            if (!append_format(buffer, size, &used, "%d,%.17g,1\n",
                               9 + ir, 1.0 + 0.25 * (double)ir)) {
                return 0;
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=E\n", element_type)) {
        return 0;
    }
    if (!quadratic) {
        int element = 1;

        for (iz = 0; iz < 2; ++iz) {
            for (ir = 0; ir < 2; ++ir) {
                int n0 = iz * 3 + ir + 1;
                int n1 = iz * 3 + ir + 2;
                int n2 = (iz + 1) * 3 + ir + 2;
                int n3 = (iz + 1) * 3 + ir + 1;

                if (!append_format(buffer, size, &used,
                                   "%d,%d,%d,%d,%d\n", element, n0, n1, n2,
                                   n3)) {
                    return 0;
                }
                ++element;
            }
        }
    } else {
        int element = 1;

        for (ir = 0; ir < 2; ++ir) {
            int bl = 2 * ir + 1;
            int br = 2 * ir + 3;
            int tr = 9 + 2 * ir + 2;
            int tl = 9 + 2 * ir;
            int bm = 2 * ir + 2;
            int rm = 7 + ir;
            int tm = 9 + 2 * ir + 1;
            int lm = 6 + ir;

            if (!append_format(buffer, size, &used,
                               "%d,%d,%d,%d,%d,%d,%d,%d,%d\n", element, bl,
                               br, tr, tl, bm, rm, tm, lm)) {
                return 0;
            }
            ++element;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n*BOUNDARY\n")) {
        return 0;
    }
    if (!quadratic) {
        for (iz = 0; iz <= 2; ++iz) {
            for (ir = 0; ir <= 2; ++ir) {
                int node = iz * 3 + ir + 1;
                double r = 1.0 + 0.5 * (double)ir;
                double z = 0.5 * (double)iz;

                if (ir == 1 && iz == 1) {
                    continue;
                }
                if (!append_format(buffer, size, &used,
                                   "%d,1,1,%.17g\n%d,2,2,%.17g\n", node,
                                   a * r, node, b * z)) {
                    return 0;
                }
            }
        }
    } else {
        for (ir = 0; ir <= 4; ++ir) {
            double r = 1.0 + 0.25 * (double)ir;
            if (!append_format(buffer, size, &used,
                               "%d,1,1,%.17g\n%d,2,2,0\n", ir + 1, a * r,
                               ir + 1)) {
                return 0;
            }
        }
        for (ir = 0; ir <= 4; ir += 2) {
            int node = 6 + ir / 2;
            double r = 1.0 + 0.25 * (double)ir;
            if (node == 7) {
                continue;
            }
            if (!append_format(buffer, size, &used,
                               "%d,1,1,%.17g\n%d,2,2,%.17g\n", node,
                               a * r, node, 0.5 * b)) {
                return 0;
            }
        }
        for (ir = 0; ir <= 4; ++ir) {
            double r = 1.0 + 0.25 * (double)ir;
            if (!append_format(buffer, size, &used,
                               "%d,1,1,%.17g\n%d,2,2,%.17g\n", 9 + ir,
                               a * r, 9 + ir, b)) {
                return 0;
            }
        }
    }
    return append_format(
        buffer, size, &used,
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=E\nS,E\n"
        "*NODE FILE\nU,RF,ROT,NT\n*EL FILE\nS,E\n*END STEP\n");
}

/*
 * 构造轴对称 CAX8R 厚壁圆筒网格输入：r∈[1,2]、z∈[0,1]，径向
 * radial_count 个二次单元、轴向单层，内壁第一单元面 4 受死压力。
 * buffer、size：输出缓冲区及大小；radial_count：径向单元数；pressure：内压。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
int build_2d_axisym_cylinder_cax8_input(char *buffer, size_t size,
                                               int radial_count,
                                               double pressure)
{
    size_t used = 0;
    int ir;
    int element;

    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (ir = 0; ir <= 2 * radial_count; ++ir) {
        double r = 1.0 + (double)ir / (double)(2 * radial_count);

        if (!append_format(buffer, size, &used, "%d,%.17g,0\n",
                           ir + 1, r)) {
            return 0;
        }
    }
    for (ir = 0; ir <= 2 * radial_count; ir += 2) {
        double r = 1.0 + (double)ir / (double)(2 * radial_count);
        int node = 2 * radial_count + 2 + ir / 2;

        if (!append_format(buffer, size, &used, "%d,%.17g,0.5\n", node,
                           r)) {
            return 0;
        }
    }
    for (ir = 0; ir <= 2 * radial_count; ++ir) {
        double r = 1.0 + (double)ir / (double)(2 * radial_count);
        int node = 3 * radial_count + 3 + ir;

        if (!append_format(buffer, size, &used, "%d,%.17g,1\n", node,
                           r)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=CAX8R,ELSET=E\n")) {
        return 0;
    }
    element = 1;
    for (ir = 0; ir < radial_count; ++ir) {
        int bl = 2 * ir + 1;
        int br = 2 * ir + 3;
        int tr = 3 * radial_count + 5 + 2 * ir;
        int tl = 3 * radial_count + 3 + 2 * ir;
        int bm = 2 * ir + 2;
        int rm = 2 * radial_count + 3 + ir;
        int tm = 3 * radial_count + 4 + 2 * ir;
        int lm = 2 * radial_count + 2 + ir;

        if (!append_format(buffer, size, &used,
                           "%d,%d,%d,%d,%d,%d,%d,%d,%d\n", element, bl, br,
                           tr, tl, bm, rm, tm, lm)) {
            return 0;
        }
        ++element;
    }
    if (!append_format(buffer, size, &used, "*ELSET,ELSET=EIN\n1\n"
                       "*NSET,NSET=OUTER\n")) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%d\n%d\n%d\n",
                       2 * radial_count + 1, 3 * radial_count + 2,
                       5 * radial_count + 3)) {
        return 0;
    }
    return append_format(
        buffer, size, &used,
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\nOUTER,1,1\n1,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
        "*DLOAD\nEIN,P4,%.17g\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
        pressure);
}

/*
 * 检查二维超弹性单元在均质变形下的切线对称性、中心差分一致性、能量共轭。
 * name：测试输入文件名；mesh、section：单单元网格和截面厚度行；
 * hyper_text：超弹性材料文本；plane_stress：是否平面应力单元；
 * axisymmetric：是否轴对称单元；volume：参考构型体积（含厚度或 2*pi*r）；
 * deformation：预期 3x3 变形梯度（平面应力时厚度分量由积分点 Ezz 反算）。
 * 无返回值；检查结果直接累计到测试计数。
 */
void check_2d_hyperelastic_tangent_energy(
    const char *name, const char *mesh, const char *section,
    const char *hyper_text, int plane_stress, int axisymmetric,
    double volume, const double deformation[3][3])
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxNlElementCache cache;
    CcxError error;
    CcxSolidPointResult points[27];
    double u_local[CCX_MAX_ELEMENT_DOFS];
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double k_local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double f_plus[CCX_MAX_ELEMENT_DOFS];
    double f_minus[CCX_MAX_ELEMENT_DOFS];
    double perturbed[CCX_MAX_ELEMENT_DOFS];
    double f_used[3][3];
    double f_copy[3][3];
    double h[3][3];
    double dc[3][3];
    double de[6];
    double reference_stress[6];
    double reference_tangent[36];
    double f_dot_u = 0.0;
    double energy_derivative = 0.0;
    double max_stiffness = 0.0;
    double max_difference;
    double step = 1.0e-7;
    int point_count = 0;
    int dof_count;
    int node;
    int i;
    int j;
    int k;
    int status;

    status = nl_test_parse_hyper_element(name, mesh, section, hyper_text,
                                         &model, &spec, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    dof_count = cache.local_dof_count;
    NL_REQUIRE(dof_count <= CCX_MAX_ELEMENT_DOFS,
               "二维超弹性单元自由度数超限");
    memset(u_local, 0, sizeof(u_local));
    for (node = 0; node < cache.node_count; ++node) {
        double x = cache.reference_coordinates[node][0];
        double y = cache.reference_coordinates[node][1];

        if (axisymmetric) {
            u_local[node * 2] = (deformation[0][0] - 1.0) * x;
            u_local[node * 2 + 1] = (deformation[1][1] - 1.0) * y;
        } else {
            u_local[node * 2] = (deformation[0][0] - 1.0) * x +
                                deformation[0][1] * y;
            u_local[node * 2 + 1] = deformation[1][0] * x +
                                    (deformation[1][1] - 1.0) * y;
        }
    }
    status = nl_solid_internal(&cache, u_local, f_local, k_local, points,
                               &point_count, NULL, NULL, NULL, NULL, 0.0,
                               0.0, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            max_stiffness =
                fmax(max_stiffness,
                     fabs(k_local[(size_t)i * (size_t)dof_count +
                                  (size_t)j]));
        }
    }
    NL_CHECK(max_stiffness > 0.0, "二维超弹性切线刚度应为非零");
    for (i = 0; i < dof_count; ++i) {
        for (j = i + 1; j < dof_count; ++j) {
            NL_CHECK(
                fabs(k_local[(size_t)i * (size_t)dof_count + (size_t)j] -
                     k_local[(size_t)j * (size_t)dof_count + (size_t)i]) <=
                    1.0e-8 * fmax(1.0, max_stiffness),
                "二维超弹性切线刚度应保持对称");
        }
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] += step;
        status = nl_solid_internal(&cache, perturbed, f_plus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = nl_solid_internal(&cache, perturbed, f_minus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double derivative =
                (f_plus[i] - f_minus[i]) / (2.0 * step);
            NL_CHECK(
                fabs(derivative -
                     k_local[(size_t)i * (size_t)dof_count + (size_t)j]) <=
                    1.0e-3 * fmax(1.0, max_stiffness),
                "二维超弹性切线应与内力中心差分一致");
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            f_used[i][j] = deformation[i][j];
        }
    }
    if (plane_stress) {
        double factor = 1.0 + 2.0 * points[0].strain[2];

        NL_REQUIRE(factor > 0.0 && isfinite(factor),
                   "平面应力超弹性积分点 Ezz 应给出正厚度伸长");
        f_used[2][2] = sqrt(factor);
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            f_copy[i][j] = f_used[i][j];
        }
    }
    status = ccx_neo_hooke_stress_tangent(cache.material, f_copy,
                                          reference_stress,
                                          reference_tangent, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            h[i][j] = f_used[i][j] - ((i == j) ? 1.0 : 0.0);
        }
    }
    if (!axisymmetric) {
        h[2][2] = 0.0;
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            dc[i][j] = 0.0;
            for (k = 0; k < 3; ++k) {
                dc[i][j] += h[k][i] * f_used[k][j] +
                            f_used[k][i] * h[k][j];
            }
        }
    }
    de[0] = 0.5 * dc[0][0];
    de[1] = 0.5 * dc[1][1];
    de[2] = 0.5 * dc[2][2];
    de[3] = dc[0][1];
    de[4] = dc[0][2];
    de[5] = dc[1][2];
    for (i = 0; i < dof_count; ++i) {
        f_dot_u += f_local[i] * u_local[i];
    }
    for (i = 0; i < 6; ++i) {
        energy_derivative += reference_stress[i] * de[i];
    }
    energy_derivative *= volume;
    max_difference = fabs(f_dot_u - energy_derivative);
    NL_CHECK(max_difference <=
                 1.0e-6 * fmax(1.0, fabs(energy_derivative)),
             "二维超弹性内力虚功 f·u 应等于参考材料应力虚功");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查二维减缩超弹性单元零位移切线与等效线弹性刚度（含沙漏项）一致。
 * name：测试输入文件名；mesh：单单元网格文本；section：截面厚度行文本。
 * 无返回值；结果直接累计到测试计数。等效线弹性模量由超弹性材料在单位变形
 * 处的切线提取；同时比较两条路径的沙漏稳定刚度矩阵，确认超弹性沙漏剪切
 * 模量回退与线性静力使用相同的 K_hg，CAX8R 无沙漏项时两者均为零。
 */
void check_2d_reduced_hyperelastic_zero_tangent(const char *name,
                                                       const char *mesh,
                                                       const char *section,
                                                       const char *hyper_material)
{
    char linear_name[160];
    char linear_text[256];
    CcxModel hyper_model;
    CcxAnalysisSpec hyper_spec;
    CcxModel linear_model;
    CcxAnalysisSpec linear_spec;
    CcxError error;
    CcxNlElementCache hyper_cache;
    CcxNlElementCache linear_cache;
    double young = 0.0;
    double poisson = 0.0;
    double u_zero[CCX_MAX_ELEMENT_DOFS];
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double k_hyper[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double k_linear[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double hg_hyper[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double hg_linear[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double max_linear = 0.0;
    double max_difference = 0.0;
    double max_hourglass = 0.0;
    double max_hourglass_difference = 0.0;
    int dof_count;
    int status;
    int i;
    int j;

    ccx_model_init(&hyper_model);
    ccx_analysis_spec_init(&hyper_spec);
    ccx_model_init(&linear_model);
    ccx_analysis_spec_init(&linear_spec);
    ccx_error_init(&error);
    status = nl_test_parse_hyper_element(
        name, mesh, section, hyper_material, &hyper_model, &hyper_spec,
        &hyper_cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_test_hyperelastic_moduli(hyper_cache.material, &young,
                                         &poisson, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(linear_text, sizeof(linear_text),
             "*ELASTIC\n%.17g,%.17g\n", young, poisson);
    snprintf(linear_name, sizeof(linear_name), "%s_linear.inp", name);
    status = nl_test_parse_hyper_element(
        linear_name, mesh, section, linear_text, &linear_model,
        &linear_spec, &linear_cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    dof_count = hyper_cache.local_dof_count;
    NL_REQUIRE(linear_cache.local_dof_count == dof_count,
               "二维减缩超弹性零切线线性对照自由度数应一致");
    memset(u_zero, 0, sizeof(u_zero));
    status = nl_solid_internal(&hyper_cache, u_zero, f_local, k_hyper,
                               NULL, NULL, NULL, NULL, NULL, NULL, 0.0,
                               0.0, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_stiffness(&linear_cache.solid,
                                 linear_cache.material, k_linear, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_hourglass_stiffness(&hyper_cache.solid,
                                           hyper_cache.material, hg_hyper,
                                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_hourglass_stiffness(&linear_cache.solid,
                                           linear_cache.material, hg_linear,
                                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            size_t index = (size_t)i * (size_t)dof_count + (size_t)j;
            double linear_value = fabs(k_linear[index]);
            double difference = fabs(k_hyper[index] - k_linear[index]);
            double hourglass_value = fabs(hg_linear[index]);
            double hourglass_difference =
                fabs(hg_hyper[index] - hg_linear[index]);

            if (linear_value > max_linear) {
                max_linear = linear_value;
            }
            if (difference > max_difference) {
                max_difference = difference;
            }
            if (hourglass_value > max_hourglass) {
                max_hourglass = hourglass_value;
            }
            if (hourglass_difference > max_hourglass_difference) {
                max_hourglass_difference = hourglass_difference;
            }
        }
    }
    NL_CHECK(max_linear > 0.0,
             "二维减缩超弹性零位移切线应非零");
    NL_CHECK(max_difference <= 1.0e-6 * fmax(1.0, max_linear),
             "二维减缩超弹性零位移切线应与等效线弹性刚度（含沙漏）一致");
    NL_CHECK(max_hourglass_difference <=
                 1.0e-8 * fmax(1.0, max_hourglass),
             "超弹性与线弹性路径的参考构型沙漏刚度应完全一致");
    if (hyper_cache.solid.type == CCX_ELEMENT_CAX8R) {
        NL_CHECK(max_hourglass == 0.0,
                 "CAX8R 2x2 减缩积分不应设置额外沙漏刚度");
    } else {
        NL_CHECK(max_hourglass > 0.0,
                 "单点减缩单元应具有非零沙漏刚度");
    }
    free(hyper_cache.local_stiffness);
    free(linear_cache.local_stiffness);
    ccx_analysis_spec_free(&linear_spec);
    ccx_model_free(&linear_model);
    ccx_analysis_spec_free(&hyper_spec);
    ccx_model_free(&hyper_model);
}

/*
 * 检查二维减缩超弹性单元在非均匀位移下的切线对称性与中心差分一致性。
 * name：测试输入文件名；mesh：单单元网格文本；section：截面厚度行文本；
 * u_local：单元局部节点位移；dof_count：自由度数量。
 * 无返回值；结果直接累计到测试计数。材料为 Neo-Hooke，平面应力 CPS4R
 * 切线包含面外缩聚，单点单元切线还包含常值沙漏刚度。
 */
void check_2d_reduced_hyperelastic_tangent(
    const char *name, const char *mesh, const char *section,
    const double *u_local, int dof_count)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double k_local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double f_plus[CCX_MAX_ELEMENT_DOFS];
    double f_minus[CCX_MAX_ELEMENT_DOFS];
    double perturbed[CCX_MAX_ELEMENT_DOFS];
    double max_stiffness = 0.0;
    double step = 1.0e-7;
    int status;
    int i;
    int j;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = nl_test_parse_hyper_element(
        name, mesh, section, nl_hyperelastic_material_texts[0], &model,
        &spec, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(cache.local_dof_count == dof_count,
               "二维减缩超弹性单元自由度数应与测试数组一致");
    status = nl_solid_internal(&cache, u_local, f_local, k_local, NULL,
                               NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                               &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            max_stiffness =
                fmax(max_stiffness,
                     fabs(k_local[(size_t)i * (size_t)dof_count +
                                  (size_t)j]));
        }
    }
    NL_CHECK(max_stiffness > 0.0,
             "二维减缩超弹性大变形切线应为非零");
    for (i = 0; i < dof_count; ++i) {
        for (j = i + 1; j < dof_count; ++j) {
            NL_CHECK(
                fabs(k_local[(size_t)i * (size_t)dof_count + (size_t)j] -
                     k_local[(size_t)j * (size_t)dof_count + (size_t)i]) <=
                    1.0e-6 * fmax(1.0, max_stiffness),
                "二维减缩超弹性切线应保持对称");
        }
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] += step;
        status = nl_solid_internal(&cache, perturbed, f_plus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = nl_solid_internal(&cache, perturbed, f_minus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double derivative = (f_plus[i] - f_minus[i]) / (2.0 * step);
            NL_CHECK(
                fabs(derivative -
                     k_local[(size_t)i * (size_t)dof_count + (size_t)j]) <=
                    2.0e-3 * fmax(1.0, max_stiffness),
                "二维减缩超弹性切线应与内力中心差分一致");
        }
    }
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造带对称边界和右端表面压力的单单元泡沫超弹性立方体输入。
 * buffer、size：输出缓冲区和字节数；element_type：C3D8、C3D8R 或 C3D20R；
 * material_text：材料定义文本；model_extra：*STEP 前附加文本（表面、振幅等）；
 * step_keyword：*STEP 选项附加文本；static_text：*STATIC 及其数据行；
 * load_text：分析步内载荷文本；output_text：分析步内输出请求文本。
 * 返回值：成功返回 1，单元类型不支持或缓冲区不足返回 0。
 * 边界条件为 x=0、y=0、z=0 三个对称面的法向位移固定，右端面 S4 施加
 * *DSLOAD 压力；该设置允许均匀单轴拉伸/压缩的解析变形场。
 */
int build_hyperfoam_cube_input(char *buffer, size_t size,
                                      const char *element_type,
                                      const char *material_text,
                                      const char *model_extra,
                                      const char *step_keyword,
                                      const char *static_text,
                                      const char *load_text,
                                      const char *output_text)
{
    size_t used = 0;
    int twenty = strcmp(element_type, "C3D20R") == 0;

    if (strcmp(element_type, "C3D8") != 0 &&
        strcmp(element_type, "C3D8R") != 0 && !twenty) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    if (twenty) {
        if (!append_format(
                buffer, size, &used,
                "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                "9,0.5,0,0\n10,1,0.5,0\n11,0.5,1,0\n12,0,0.5,0\n"
                "13,0.5,0,1\n14,1,0.5,1\n15,0.5,1,1\n16,0,0.5,1\n"
                "17,0,0,0.5\n18,1,0,0.5\n19,1,1,0.5\n20,0,1,0.5\n"
                "*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"
                "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20\n"
                "*NSET,NSET=X0\n1,4,5,8,12,16,17,20\n"
                "*NSET,NSET=Y0\n1,2,5,6,9,13,17,18\n"
                "*NSET,NSET=Z0\n1,2,3,4,9,10,11,12\n")) {
            return 0;
        }
    } else if (!append_format(
                   buffer, size, &used,
                   "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                   "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                   "*ELEMENT,TYPE=%s,ELSET=EALL\n"
                   "1,1,2,3,4,5,6,7,8\n"
                   "*NSET,NSET=X0\n1,4,5,8\n"
                   "*NSET,NSET=Y0\n1,2,5,6\n"
                   "*NSET,NSET=Z0\n1,2,3,4\n",
                   element_type)) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "%s"
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                       "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
                       "%s"
                       "*STEP%s\n%s%s%s*END STEP\n",
                       material_text, model_extra, step_keyword, static_text,
                       load_text, output_text)) {
        return 0;
    }
    return 1;
}

/*
 * 比较两个非线性静力结果在全部节点上的位移、转角和积分点应力最大绝对差。
 * a、b：结果；node_count：节点数量；element_count：单元数量。
 * 返回值：最大绝对差。
 */
double nl_kinematic_result_difference(const CcxStaticResult *a,
                                             const CcxStaticResult *b,
                                             ccx_int node_count,
                                             ccx_int element_count)
{
    double maximum = 0.0;
    ccx_int i;
    ccx_int e;

    for (i = 0; i < node_count * 3; ++i) {
        double difference;

        difference = fabs(a->displacements[i] - b->displacements[i]);
        if (difference > maximum) {
            maximum = difference;
        }
        difference = fabs(a->rotations[i] - b->rotations[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    for (e = 0; e < element_count; ++e) {
        ccx_int offset = a->element_ip_offset[e];
        ccx_int offset_b = b->element_ip_offset[e];
        int ip;

        for (ip = 0; ip < a->element_ip_count[e]; ++ip) {
            int component;

            for (component = 0; component < 6; ++component) {
                double difference =
                    fabs(a->element_stress[(offset + ip) * 6 + component] -
                         b->element_stress[(offset_b + ip) * 6 + component]);
                if (difference > maximum) {
                    maximum = difference;
                }
            }
        }
    }
    return maximum;
}

/*
 * 计算非线性静力结果全部节点位移和转角的最大绝对值。
 * result：结果；node_count：节点数量。返回值：最大绝对值。
 */
double nl_kinematic_result_scale(const CcxStaticResult *result,
                                        ccx_int node_count)
{
    double scale = 0.0;
    ccx_int i;

    for (i = 0; i < node_count * 3; ++i) {
        if (fabs(result->displacements[i]) > scale) {
            scale = fabs(result->displacements[i]);
        }
        if (fabs(result->rotations[i]) > scale) {
            scale = fabs(result->rotations[i]);
        }
    }
    return scale;
}
