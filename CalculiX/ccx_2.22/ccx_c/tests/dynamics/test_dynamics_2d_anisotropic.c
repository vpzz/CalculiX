#include "test_dynamics_common.h"

/* 二维动力测试覆盖的四边形实体类型（完全积分与减缩积分、面内与轴对称）。 */
static const CcxElementType dyn_2d_types[6] = {
    CCX_ELEMENT_CPE4, CCX_ELEMENT_CPS4, CCX_ELEMENT_CPE4R,
    CCX_ELEMENT_CPS4R, CCX_ELEMENT_CAX4, CCX_ELEMENT_CAX4R
};

/*
 * 填充与各向同性材料 E=1000、nu=0.3 等价的一般各向异性 21 常数。
 * constants：输出 21 个常数（顺序同 *ELASTIC,TYPE=ANISOTROPIC）；scale：
 * 统一缩放因子（2 对应 E=2000）。返回值：无。
 */
static void dyn_fill_iso_constants(double constants[21], double scale)
{
    double lambda = 1000.0 * 0.3 / (1.3 * 0.4);
    double shear = 1000.0 / (2.0 * 1.3);
    double normal = lambda + 2.0 * shear;
    int i;

    for (i = 0; i < 21; ++i) {
        constants[i] = 0.0;
    }
    constants[0] = normal * scale;
    constants[1] = lambda * scale;
    constants[2] = normal * scale;
    constants[3] = lambda * scale;
    constants[4] = lambda * scale;
    constants[5] = normal * scale;
    constants[9] = shear * scale;
    constants[14] = shear * scale;
    constants[20] = shear * scale;
}

/*
 * 构造含密度的各向异性材料定义文本。
 * buffer、size：输出缓冲区及容量；scale：各向同性等价的缩放因子。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int dyn_build_aniso_material(char *buffer, size_t size, double scale)
{
    double constants[21];
    size_t used;
    int i;
    int length;

    dyn_fill_iso_constants(constants, scale);
    length = snprintf(buffer, size,
                      "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n");
    if (length < 0 || (size_t)length >= size) {
        return 0;
    }
    used = (size_t)length;
    for (i = 0; i < 21; ++i) {
        length = snprintf(buffer + used, size - used, "%s%.17g",
                          i == 0 ? "" : ",", constants[i]);
        if (length < 0 || (size_t)length >= size - used) {
            return 0;
        }
        used += (size_t)length;
    }
    length = snprintf(buffer + used, size - used, "\n*DENSITY\n1.\n");
    return length > 0 && (size_t)length < size - used;
}

/*
 * 构造四边形二维实体的网格、节点集文本。
 * type：二维类型；buffer、size：输出缓冲区及容量；平面单元生成单位正方形
 * 及 LEFT/BOT/RIGHT，轴对称单元生成 r=1..2、z=0..1 及 BOT/TOP。
 * 返回值：成功返回 1，失败返回 0。
 */
static int dyn_build_quad_mesh(CcxElementType type, char *buffer, size_t size)
{
    int axisym = ccx_element_type_is_axisymmetric(type);
    int length;

    if (axisym) {
        length = snprintf(
            buffer, size,
            "*NODE,NSET=NALL\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
            "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n"
            "*NSET,NSET=BOT\n1,2\n*NSET,NSET=TOP\n3,4\n",
            ccx_element_type_info(type)->name);
    } else {
        length = snprintf(
            buffer, size,
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n"
            "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
            "*NSET,NSET=RIGHT\n2,3\n",
            ccx_element_type_info(type)->name);
    }
    return length > 0 && (size_t)length < size;
}

/*
 * 构造二维实体动力分析输入文本。
 * type：二维类型；material：材料块；step_block：动力分析步文本；
 * buffer、size：输出缓冲区及容量。平面单元约束 LEFT x 与 BOT y，轴对称单元
 * 约束底边轴向。返回值：成功返回 1，失败返回 0。
 */
static int dyn_build_input(CcxElementType type, const char *material,
                           const char *step_block, char *buffer, size_t size)
{
    char mesh[2048];
    const char *boundary;
    int length;

    if (!dyn_build_quad_mesh(type, mesh, sizeof(mesh))) {
        return 0;
    }
    boundary = ccx_element_type_is_axisymmetric(type)
                   ? "*BOUNDARY\nBOT,2,2\n"
                   : "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n";
    length = snprintf(buffer, size,
                      "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
                      "%s%s",
                      mesh, material, boundary, step_block);
    return length > 0 && (size_t)length < size;
}

/*
 * 运行一个二维动力算例并返回结果。
 * name：输入文件名；text：输入文本；model、spec、result、error：输出参数。
 * 返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int dyn_run_2d_case(const char *name, const char *text,
                           CcxModel *model, CcxAnalysisSpec *spec,
                           CcxStaticResult *result, CcxError *error)
{
    return run_dyn_case(name, text, model, spec, result, error);
}

/*
 * 检查二维实体各向异性隐式/显式动力路径使用对应 D 矩阵并与各向同性退化
 * 材料结果一致；刚度加倍各向异性与 E=2000 各向同性一致。
 */
void test_2d_anisotropic_dynamics(void)
{
    static const char *const iso1000 =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n";
    static const char *const iso2000 =
        "*MATERIAL,NAME=EL\n*ELASTIC\n2000.,0.3\n*DENSITY\n1.\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n*CLOAD\n3,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n*CLOAD\n3,1,1.\n*END STEP\n";
    char aniso1000[4096];
    char aniso2000[4096];
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int t;
    int scheme;
    int doubled;
    int status;
    int i;

    DYN_REQUIRE(dyn_build_aniso_material(aniso1000, sizeof(aniso1000), 1.0),
                "构造二维各向异性材料失败");
    DYN_REQUIRE(dyn_build_aniso_material(aniso2000, sizeof(aniso2000), 2.0),
                "构造二维刚度加倍各向异性材料失败");

    for (t = 0; t < 6; ++t) {
        CcxElementType type = dyn_2d_types[t];
        const char *type_name = ccx_element_type_info(type)->name;

        for (scheme = 0; scheme < 2; ++scheme) {
            const char *step = scheme == 0 ? implicit_step : explicit_step;
            const char *scheme_name = scheme == 0 ? "imp" : "exp";

            for (doubled = 0; doubled < 2; ++doubled) {
                const char *iso_material = doubled ? iso2000 : iso1000;
                const char *aniso_material =
                    doubled ? aniso2000 : aniso1000;
                double expected_scale;

                snprintf(name, sizeof(name), "aniso2d_dyn_%s_%s_iso.inp",
                         scheme_name, type_name);
                DYN_REQUIRE(dyn_build_input(type, iso_material, step, text,
                                            sizeof(text)),
                            "构造二维各向同性动力输入失败");
                status = dyn_run_2d_case(name, text, &model, &spec,
                                         &reference, &error);
                DYN_REQUIRE(status == CCX_OK, error.message);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
                snprintf(name, sizeof(name), "aniso2d_dyn_%s_%s_aniso.inp",
                         scheme_name, type_name);
                DYN_REQUIRE(dyn_build_input(type, aniso_material, step, text,
                                            sizeof(text)),
                            "构造二维各向异性动力输入失败");
                status = dyn_run_2d_case(name, text, &model, &spec, &result,
                                         &error);
                DYN_REQUIRE(status == CCX_OK, error.message);
                diff = dynamic_disp_difference(&result, &reference,
                                               model.node_count * 3);
                scale = 0.0;
                for (i = 0; i < model.node_count * 3; ++i) {
                    if (fabs(reference.displacements[i]) > scale) {
                        scale = fabs(reference.displacements[i]);
                    }
                }
                expected_scale = doubled ? 1.0 : 1.0;
                DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0) * expected_scale,
                          "二维各向异性退化动力位移应与各向同性一致");
                ccx_static_result_free(&result);
                ccx_static_result_free(&reference);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}
