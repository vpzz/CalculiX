#include "test_solids_common.h"
#include "material_nl.h"
#include "output.h"

/*
 * 判断文件是否包含指定子串。
 * path：文件路径；needle：目标子串。返回值：包含返回 1，否则返回 0。
 */
static int s127_file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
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
 * 构造全约束 C3D8 单元均匀应变场输入，供各向异性蠕变静力算例使用。
 * buffer：输出缓冲区；size：缓冲区大小；material：材料块；
 * orientation_block：截面方向块（空串表示无方向）；step_block：分析步块；
 * output_block：输出块。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 * 均匀应变取 exx=0.02、eyy=-0.01、ezz=0.05、gxy=0.03、gxz=-0.02、
 * gyz=0.04，八个节点各自由度全部按仿射位移场指定为约束。
 */
static int s127_build_cube(const char *material,
                           const char *orientation_block,
                           const char *step_block,
                           const char *output_block, char *buffer,
                           size_t size)
{
    static const double coordinates[8][3] = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0},
        {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0},
        {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0}
    };
    const double exx = 0.02;
    const double eyy = -0.01;
    const double ezz = 0.05;
    const double gxy = 0.03;
    const double gxz = -0.02;
    const double gyz = 0.04;
    size_t used = 0;
    int i;
    int written;

    written = snprintf(buffer + used, size - used, "*NODE,NSET=NALL\n");
    if (written < 0 || (size_t)written >= size - used) {
        return 0;
    }
    used += (size_t)written;
    for (i = 0; i < 8; ++i) {
        written = snprintf(buffer + used, size - used,
                           "%d,%.17g,%.17g,%.17g\n", i + 1,
                           coordinates[i][0], coordinates[i][1],
                           coordinates[i][2]);
        if (written < 0 || (size_t)written >= size - used) {
            return 0;
        }
        used += (size_t)written;
    }
    written = snprintf(buffer + used, size - used,
                       "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
                       "1,1,2,3,4,5,6,7,8\n%s%s"
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M%s\n"
                       "%s*BOUNDARY\n",
                       material, orientation_block,
                       orientation_block[0] != '\0' ? ",ORIENTATION=OR" : "",
                       step_block);
    if (written < 0 || (size_t)written >= size - used) {
        return 0;
    }
    used += (size_t)written;
    for (i = 0; i < 8; ++i) {
        double x = coordinates[i][0];
        double y = coordinates[i][1];
        double z = coordinates[i][2];
        double ux = exx * x + 0.5 * gxy * y + 0.5 * gxz * z;
        double uy = 0.5 * gxy * x + eyy * y + 0.5 * gyz * z;
        double uz = 0.5 * gxz * x + 0.5 * gyz * y + ezz * z;

        written = snprintf(buffer + used, size - used,
                           "%d,1,1,%.17g\n%d,2,2,%.17g\n%d,3,3,%.17g\n",
                           i + 1, ux, i + 1, uy, i + 1, uz);
        if (written < 0 || (size_t)written >= size - used) {
            return 0;
        }
        used += (size_t)written;
    }
    written = snprintf(buffer + used, size - used, "%s*END STEP\n",
                       output_block);
    return written >= 0 && (size_t)written < size - used;
}

/*
 * 运行一个各向异性蠕变立方体输入。
 * name：输入文件名；text：输入文本；model、spec、result：输出对象；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int s127_run_case(const char *name, const char *text, CcxModel *model,
                         CcxAnalysisSpec *spec, CcxStaticResult *result,
                         CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_solid_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 测试各向异性弹性+ Norton 蠕变三维实体小应变静力：*VISCO 固定时间增量、
 * 与材料点历史一致、材料方向旋转等价以及 DAT/FRD 输出块。
 */
void test_stage127_anisotropic_creep_solids(void)
{
    static const char *const material_creep =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,0.,1200.,0.,0.,900.,500.,400.,450.\n"
        "*CREEP\n1.e-3,1.,0.\n";
    static const char *const material_a =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200.,300.,1000.,250.,200.,900.,400.,450.,500.\n"
        "*CREEP\n1.e-3,1.,0.\n";
    static const char *const material_b =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,300.,1200.,200.,250.,900.,400.,500.,450.\n"
        "*CREEP\n1.e-3,1.,0.\n";
    static const char *const orientation_rot =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n";
    static const char *const step_block =
        "*STEP\n*VISCO,CETOL=1.,DIRECT\n0.5,1.,1.e-4,1.\n";
    static const char *const output_block =
        "*EL PRINT,ELSET=EALL\nS,CEEQ\n*EL FILE\nS,E,PEEQ,SDV\n";
    static const double uniform_strain[6] = {
        0.02, -0.01, 0.05, 0.03, -0.02, 0.04
    };
    char text[16384];
    char path[1400];
    char base[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult rotated;
    CcxMaterialHistory history;
    CcxMaterialPointResult point;
    CcxError error;
    double max_stress_diff = 0.0;
    double max_peeq_diff = 0.0;
    double half_strain[6];
    int i;
    int status;

    SOLID_REQUIRE(s127_build_cube(material_creep, "", step_block,
                                  output_block, text, sizeof(text)),
                  "构造各向异性蠕变立方体输入失败");
    status = s127_run_case("solid_s127_creep.inp", text, &model, &spec,
                           &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.is_material_nonlinear == 1 &&
                    result.free_dof_count == 0 &&
                    result.increment_count == 2 &&
                    result.history_count == 2 &&
                    fabs(result.history_times[1] - 1.0) < 1.0e-12,
                "各向异性蠕变 *VISCO 固定增量应完成两步并记录历史");
    ccx_material_history_init(&history);
    for (i = 0; i < 6; ++i) {
        half_strain[i] = 0.5 * uniform_strain[i];
    }
    status = ccx_material_solid_update_step(
        &model.materials[0], half_strain, &history, 0.5, 0.5, &point,
        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_material_solid_update_step(
        &model.materials[0], uniform_strain, &point.history, 0.5, 1.0,
        &point, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        max_stress_diff = fmax(max_stress_diff,
                               fabs(result.element_stress[i] -
                                    point.stress[i]));
    }
    SOLID_CHECK(max_stress_diff < 1.0e-7 &&
                    fabs(result.element_equivalent_plastic_strain[0] -
                         point.history.equivalent_plastic_strain) < 1.0e-9,
                "三维实体各向异性蠕变结果应与两步材料点历史一致");
    snprintf(base, sizeof(base), "%s/solid_s127_creep", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    SOLID_CHECK(s127_file_contains(path, "equivalent plastic strain") &&
                    s127_file_contains(path, "time  1.0000000E+00"),
                "各向异性蠕变 CEEQ 别名应写出最终时间与等效塑性应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    SOLID_CHECK(s127_file_contains(path, " -4  STRESS") &&
                    s127_file_contains(path, " -4  TOSTRAIN") &&
                    s127_file_contains(path, " -4  PE") &&
                    s127_file_contains(path, " -4  SDV"),
                "各向异性蠕变 FRD 应写出应力、应变、PEEQ 与 SDV 块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    SOLID_REQUIRE(s127_build_cube(material_a, "", step_block, "",
                                  text, sizeof(text)),
                  "构造各向异性蠕变旋转参考输入失败");
    status = s127_run_case("solid_s127_ref.inp", text, &model, &spec,
                           &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    SOLID_REQUIRE(s127_build_cube(material_b, orientation_rot, step_block,
                                  "", text, sizeof(text)),
                  "构造旋转各向异性蠕变输入失败");
    status = s127_run_case("solid_s127_rot.inp", text, &model, &spec,
                           &rotated, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_stress_diff = 0.0;
    for (i = 0; i < 6; ++i) {
        max_stress_diff = fmax(max_stress_diff,
                               fabs(result.element_stress[i] -
                                    rotated.element_stress[i]));
    }
    max_peeq_diff = fabs(result.element_equivalent_plastic_strain[0] -
                         rotated.element_equivalent_plastic_strain[0]);
    SOLID_CHECK(max_stress_diff < 1.0e-6 && max_peeq_diff < 1.0e-9,
                "材料方向 90 度旋转与性质轴交换的各向异性蠕变结果应等价");
    ccx_static_result_free(&result);
    ccx_static_result_free(&rotated);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
