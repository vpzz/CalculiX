#include "test_structures_common.h"
#include "output.h"

/* 立方体节点 1～8、固定底面与顶面 S1 的公共输入片段。 */
static const char *const stage110_cube_nodes =
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n";
static const char *const stage110_cube_tail =
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
    "*NSET,NSET=FIX\n1,2,3,4\n*BOUNDARY\nFIX,1,3\n"
    "*SURFACE,NAME=S1\n1,S2\n";
static const int stage110_top_ids[4] = {5, 6, 7, 8};
static const double stage110_top_coords[4][3] = {
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0},
    {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0}
};
#define STAGE110_HALF_SQRT2 0.70710678118654752440

/*
 * 按投影约束 e·(u_node-u_ref-θ_ref×r)=0 为四个顶面节点写出等价 *EQUATION。
 * buffer：输出文本；size：缓冲区大小；used：已用长度；
 * axes：各节点局部投影方向；ref：参考节点坐标。
 */
static void stage110_append_projection_equations(
    char *buffer, size_t size, size_t *used,
    const double axes[4][3], const double ref[3])
{
    int i;

    struct_append(buffer, size, used, "*EQUATION\n");
    for (i = 0; i < 4; ++i) {
        double r[3];
        double rxe[3];
        double node_coef[3];
        double ref_coef[3];
        double rot_coef[3];
        int dep = 0;
        int g;
        int count = 0;

        for (g = 0; g < 3; ++g) {
            r[g] = stage110_top_coords[i][g] - ref[g];
            if (fabs(axes[i][g]) > fabs(axes[i][dep])) {
                dep = g;
            }
        }
        rxe[0] = r[1] * axes[i][2] - r[2] * axes[i][1];
        rxe[1] = r[2] * axes[i][0] - r[0] * axes[i][2];
        rxe[2] = r[0] * axes[i][1] - r[1] * axes[i][0];
        for (g = 0; g < 3; ++g) {
            node_coef[g] = axes[i][g];
            ref_coef[g] = -axes[i][g];
            rot_coef[g] = -rxe[g];
            if (fabs(node_coef[g]) > 1.0e-12) {
                ++count;
            }
            if (fabs(ref_coef[g]) > 1.0e-12) {
                ++count;
            }
            if (fabs(rot_coef[g]) > 1.0e-12) {
                ++count;
            }
        }
        struct_append(buffer, size, used, "%d\n", count);
        struct_append(buffer, size, used, "%d,%d,%.17g\n",
                      stage110_top_ids[i], dep + 1, node_coef[dep]);
        for (g = 0; g < 3; ++g) {
            if (g != dep && fabs(node_coef[g]) > 1.0e-12) {
                struct_append(buffer, size, used, "%d,%d,%.17g\n",
                              stage110_top_ids[i], g + 1, node_coef[g]);
            }
        }
        for (g = 0; g < 3; ++g) {
            if (fabs(ref_coef[g]) > 1.0e-12) {
                struct_append(buffer, size, used, "9,%d,%.17g\n",
                              g + 1, ref_coef[g]);
            }
            if (fabs(rot_coef[g]) > 1.0e-12) {
                struct_append(buffer, size, used, "9,%d,%.17g\n",
                              g + 4, rot_coef[g]);
            }
        }
    }
}

/*
 * 判断 DAT 文件是否包含指定文本。
 * path：文件路径；needle：子串。返回值：包含返回 1，否则返回 0。
 */
static int stage110_file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[512];
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            found = 1;
            break;
        }
    }
    fclose(file);
    return found;
}

/*
 * 读取 *SECTION PRINT 统计块的总力六分量与摘要五分量。
 * path：DAT 路径；force：输出六分量；summary：输出五分量。
 * 返回值：全部解析且有限返回 1，否则返回 0。
 */
static int stage110_read_section_statistics(const char *path,
                                            double force[6],
                                            double summary[5])
{
    FILE *file = fopen(path, "r");
    char line[512];
    int got_force = 0;
    int got_summary = 0;
    int i;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (!got_force && strstr(line, "total surface force") != NULL) {
            while (fgets(line, sizeof(line), file) != NULL) {
                if (sscanf(line, "%lf %lf %lf %lf %lf %lf", &force[0],
                           &force[1], &force[2], &force[3], &force[4],
                           &force[5]) == 6) {
                    got_force = 1;
                    break;
                }
            }
        }
        if (!got_summary && strstr(line, "area, normal force") != NULL) {
            while (fgets(line, sizeof(line), file) != NULL) {
                if (sscanf(line, "%lf %lf %lf %lf %lf", &summary[0],
                           &summary[1], &summary[2], &summary[3],
                           &summary[4]) == 5) {
                    got_summary = 1;
                    break;
                }
            }
        }
    }
    fclose(file);
    if (!got_force || !got_summary) {
        return 0;
    }
    for (i = 0; i < 6; ++i) {
        if (!isfinite(force[i])) {
            return 0;
        }
    }
    for (i = 0; i < 5; ++i) {
        if (!isfinite(summary[i])) {
            return 0;
        }
    }
    return 1;
}

/*
 * 检查倾斜矩形方向投影约束、等效手动投影、未选方向自由、三方向全约束、
 * 圆柱方向随节点变化、SECTION PRINT 统计及边界冲突。
 */
void test_kinematic_orientation_structures(void)
{
    const double s = STAGE110_HALF_SQRT2;
    static const double ref_tilt[3] = {0.5, 0.5, 1.0};
    static const double ref_cyl[3] = {2.0, 0.0, 1.0};
    static const double tilted_axes[4][3] = {
        {-STAGE110_HALF_SQRT2, STAGE110_HALF_SQRT2, 0.0},
        {-STAGE110_HALF_SQRT2, STAGE110_HALF_SQRT2, 0.0},
        {-STAGE110_HALF_SQRT2, STAGE110_HALF_SQRT2, 0.0},
        {-STAGE110_HALF_SQRT2, STAGE110_HALF_SQRT2, 0.0}
    };
    static const double cyl_axes[4][3] = {
        {0.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
        {-STAGE110_HALF_SQRT2, STAGE110_HALF_SQRT2, 0.0},
        {-1.0, 0.0, 0.0}
    };
    char text[9000];
    char manual[9000];
    char base[1024];
    char dat_path[1200];
    CcxModel model;
    CcxModel manual_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec manual_spec;
    CcxStaticResult result;
    CcxStaticResult manual_result;
    CcxError error;
    ccx_int nodes[9];
    ccx_int ref;
    double force[6];
    double summary[5];
    size_t used;
    int status;
    int i;
    int g;

    snprintf(text, sizeof(text),
             "*NODE\n%s9,0.5,0.5,1\n%s"
             "*ORIENTATION,NAME=OR1\n1.,1.,0.,-1.,1.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OR1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n2\n"
             "*STEP\n*STATIC\n*BOUNDARY\n9,1,1,0.3\n9,2,2,0.2\n"
             "9,6,6,0.02\n*SECTION PRINT,SURFACE=S1,NAME=SP1\n"
             "SOF,SOM\n*END STEP\n",
             stage110_cube_nodes, stage110_cube_tail);
    status = run_structure_case("s110_tilt.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ref = ccx_model_find_node(&model, 9);
    for (i = 1; i <= 8; ++i) {
        nodes[i - 1] = ccx_model_find_node(&model, i);
    }
    nodes[8] = ref;
    for (i = 0; i < 4; ++i) {
        double u[3];
        double rigid[3];
        double lhs;
        double rhs;
        double rx = stage110_top_coords[i][0] - 0.5;
        double ry = stage110_top_coords[i][1] - 0.5;

        for (g = 0; g < 3; ++g) {
            u[g] = result.displacements[nodes[4 + i] * 3 + g];
        }
        rigid[0] = 0.3 - 0.02 * ry;
        rigid[1] = 0.2 + 0.02 * rx;
        rigid[2] = 0.0;
        lhs = -s * u[0] + s * u[1];
        rhs = -s * rigid[0] + s * rigid[1];
        STRUCT_CHECK(fabs(lhs - rhs) < 1.0e-8,
                     "倾斜矩形方向所选投影应与参考节点平移加转动一致");
    }
    snprintf(base, sizeof(base), "%s/s110_tilt", g_struct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    STRUCT_CHECK(stage110_file_contains(dat_path,
                                        "statistics for surface set S1") &&
                     stage110_read_section_statistics(dat_path, force,
                                                      summary) &&
                     fabs(summary[0] - 1.0) < 1.0e-10 &&
                     fabs(summary[2]) > 1.0e-10,
                 "方向耦合 SECTION PRINT 统计块面积或剪力无效");

    snprintf(manual, sizeof(manual), "*NODE\n%s9,0.5,0.5,1\n%s",
             stage110_cube_nodes, stage110_cube_tail);
    used = strlen(manual);
    stage110_append_projection_equations(manual, sizeof(manual), &used,
                                         tilted_axes, ref_tilt);
    struct_append(manual, sizeof(manual), &used,
                  "*STEP\n*STATIC\n*BOUNDARY\n9,1,1,0.3\n9,2,2,0.2\n"
                  "9,6,6,0.02\n*END STEP\n");
    status = run_structure_case("s110_tilt_manual.inp", manual, &manual_model,
                                &manual_spec, &manual_result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 9; ++i) {
        ccx_int node = ccx_model_find_node(&manual_model, i + 1);
        for (g = 0; g < 3; ++g) {
            STRUCT_CHECK(fabs(result.displacements[nodes[i] * 3 + g] -
                              manual_result.displacements[node * 3 + g]) <
                             1.0e-9,
                         "矩形方向耦合解应与等效手动投影方程一致");
        }
    }
    ccx_static_result_free(&manual_result);
    ccx_analysis_spec_free(&manual_spec);
    ccx_model_free(&manual_model);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n%s9,0.5,0.5,1\n%s"
             "*ORIENTATION,NAME=OR1\n1.,1.,0.,-1.,1.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OR1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n2\n"
             "*STEP\n*STATIC\n*BOUNDARY\n9,1,6\n*CLOAD\n7,2,1.\n"
             "*END STEP\n",
             stage110_cube_nodes, stage110_cube_tail);
    status = run_structure_case("s110_free.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    nodes[6] = ccx_model_find_node(&model, 7);
    STRUCT_CHECK(fabs(result.displacements[nodes[6] * 3]) > 1.0e-9 &&
                     fabs(-s * result.displacements[nodes[6] * 3] +
                          s * result.displacements[nodes[6] * 3 + 1]) <
                         1.0e-8,
                 "方向耦合未选局部方向自由度应自由且所选投影为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n%s9,0.5,0.5,1\n%s"
             "*ORIENTATION,NAME=OR90\n0.,1.,0.,-1.,0.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OR90,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n1,3\n"
             "*STEP\n*STATIC\n*BOUNDARY\n9,1,1,0.01\n9,2,2,0.02\n"
             "9,3,3,0.03\n9,4,6\n*END STEP\n",
             stage110_cube_nodes, stage110_cube_tail);
    status = run_structure_case("s110_range.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_REQUIRE(model.equation_count == 12,
                   "1～3 方向耦合应生成 12 条方程");
    for (i = 5; i <= 8; ++i) {
        ccx_int node = ccx_model_find_node(&model, i);
        STRUCT_CHECK(fabs(result.displacements[node * 3] - 0.01) < 1.0e-9 &&
                         fabs(result.displacements[node * 3 + 1] - 0.02) <
                             1.0e-9 &&
                         fabs(result.displacements[node * 3 + 2] - 0.03) <
                             1.0e-9,
                     "三局部方向全选择应将表面平移约束到参考刚体平移");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n%s9,2.,0.,1.\n%s"
             "*ORIENTATION,NAME=OC,SYSTEM=CYLINDRICAL\n"
             "0.,0.,0.,0.,0.,1.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OC,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n2\n"
             "*STEP\n*STATIC\n*BOUNDARY\n9,1,1,0.02\n9,2,2,0.01\n"
             "9,6,6,0.001\n*END STEP\n",
             stage110_cube_nodes, stage110_cube_tail);
    status = run_structure_case("s110_cyl.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ref = ccx_model_find_node(&model, 9);
    for (i = 1; i <= 8; ++i) {
        nodes[i - 1] = ccx_model_find_node(&model, i);
    }
    nodes[8] = ref;
    for (i = 0; i < 4; ++i) {
        double rx[3];
        double rigid[3];
        double lhs = 0.0;
        double rhs = 0.0;

        for (g = 0; g < 3; ++g) {
            rx[g] = stage110_top_coords[i][g] - ref_cyl[g];
            lhs += cyl_axes[i][g] *
                   result.displacements[nodes[4 + i] * 3 + g];
        }
        rigid[0] = 0.02 - 0.001 * rx[1];
        rigid[1] = 0.01 + 0.001 * rx[0];
        rigid[2] = 0.0;
        for (g = 0; g < 3; ++g) {
            rhs += cyl_axes[i][g] * rigid[g];
        }
        STRUCT_CHECK(fabs(lhs - rhs) < 1.0e-8,
                     "圆柱方向节点投影应与参考节点平移加转动一致");
    }
    snprintf(manual, sizeof(manual), "*NODE\n%s9,2.,0.,1.\n%s",
             stage110_cube_nodes, stage110_cube_tail);
    used = strlen(manual);
    stage110_append_projection_equations(manual, sizeof(manual), &used,
                                         cyl_axes, ref_cyl);
    struct_append(manual, sizeof(manual), &used,
                  "*STEP\n*STATIC\n*BOUNDARY\n9,1,1,0.02\n9,2,2,0.01\n"
                  "9,6,6,0.001\n*END STEP\n");
    status = run_structure_case("s110_cyl_manual.inp", manual, &manual_model,
                                &manual_spec, &manual_result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 9; ++i) {
        ccx_int node = ccx_model_find_node(&manual_model, i + 1);
        for (g = 0; g < 3; ++g) {
            STRUCT_CHECK(fabs(result.displacements[nodes[i] * 3 + g] -
                              manual_result.displacements[node * 3 + g]) <
                             1.0e-9,
                         "圆柱方向耦合解应与逐节点手动投影方程一致");
        }
    }
    ccx_static_result_free(&manual_result);
    ccx_analysis_spec_free(&manual_spec);
    ccx_model_free(&manual_model);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n%s9,0.5,0.5,1\n%s"
             "*ORIENTATION,NAME=OR1\n1.,1.,0.,-1.,1.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OR1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n2\n"
             "*BOUNDARY\n5,1,1\n*STEP\n*STATIC\n*END STEP\n",
             stage110_cube_nodes, stage110_cube_tail);
    status = run_structure_case("s110_fixed_dep.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "固定") != NULL,
                 "方向耦合依赖自由度被固定边界约束应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
