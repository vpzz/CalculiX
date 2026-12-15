#include "test_eigen_common.h"

/* 二维特征值测试覆盖的四边形实体类型（完全积分与减缩积分、面内与轴对称）。 */
static const CcxElementType eigen_2d_types[6] = {
    CCX_ELEMENT_CPE4, CCX_ELEMENT_CPS4, CCX_ELEMENT_CPE4R,
    CCX_ELEMENT_CPS4R, CCX_ELEMENT_CAX4, CCX_ELEMENT_CAX4R
};

/*
 * 填充与各向同性材料 E=1000、nu=0.3 等价的一般各向异性 21 常数。
 * constants：输出 21 个常数（顺序同 *ELASTIC,TYPE=ANISOTROPIC）；scale：
 * 统一缩放因子。返回值：无。
 */
static void eigen_fill_iso_constants(double constants[21], double scale)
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
 * buffer、size：输出缓冲区及容量；scale：各向同性等价矩阵的统一缩放；
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int eigen_build_aniso_material(char *buffer, size_t size, double scale)
{
    double constants[21];
    size_t used = 0;
    int i;
    int length;

    eigen_fill_iso_constants(constants, scale);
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
    if (length < 0 || (size_t)length >= size - used) {
        return 0;
    }
    return 1;
}

/*
 * 检查数值是否在给定相对容差内相等等。
 * first、second：待比较数值；relative_tolerance：相对容差。
 * 返回值：相等返回 1，否则返回 0。
 */
static int eigen_close_enough(double first, double second,
                              double relative_tolerance)
{
    double scale = fmax(1.0, fmax(fabs(first), fabs(second)));
    return fabs(first - second) <= relative_tolerance * scale;
}

/*
 * 构造四边形二维实体的节点、单元和节点集文本。
 * type：二维类型（CPE4/CPS4/CPE4R/CPS4R/CAX4/CAX4R）；buffer、size：输出
 * 缓冲区及容量。平面单元生成单位正方形及 LEFT/BOT/RIGHT 节点集；轴对称单元
 * 生成 r=1..2、z=0..1 及 BOT/TOP 节点集。返回值：成功返回 1，失败返回 0。
 */
static int eigen_build_quad_mesh(CcxElementType type, char *buffer, size_t size)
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
 * 构造二维实体特征值分析输入文本。
 * type：二维类型；material：材料块；step_block：分析步文本（可包含线性静力
 * 预载和后续特征值/屈曲步）；buffer、size：输出缓冲区及容量。
 * 返回值：成功返回 1，失败返回 0。
 */
static int eigen_build_input(CcxElementType type, const char *material,
                             const char *step_block, char *buffer,
                             size_t size)
{
    char mesh[2048];
    const char *boundary;
    int length;

    if (!eigen_build_quad_mesh(type, mesh, sizeof(mesh))) {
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
 * 运行一个二维特征值算例并检查成功与模态数量。
 * name：输入文件名；text：输入文本；model、spec、result、error：输出参数。
 * 返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int eigen_run_2d_case(const char *name, const char *text,
                             CcxModel *model, CcxAnalysisSpec *spec,
                             CcxEigenResult *result, CcxError *error)
{
    int status;

    status = run_eigen_case(name, text, model, spec, result, error);
    if (status == CCX_OK && result->mode_count != 1) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "二维模态数量应为 1");
        return error->code;
    }
    return status;
}

/*
 * 检查二维实体各向异性模态、线性静力预载模态和屈曲路径使用对应 D 矩阵：
 * 各向同性退化与 E、nu 结果一致，刚度加倍使特征值加倍，预载/屈曲与
 * 各向同性退化一致。
 */
void test_2d_anisotropic_eigen(void)
{
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n";
    static const char *const frequency_step =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const plane_preload_step =
        "*STEP\n*STATIC\n*CLOAD\n2,1,-1.\n3,1,-1.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const plane_buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n2,1,-1.\n3,1,-1.\n*END STEP\n";
    static const char *const axisym_preload_step =
        "*STEP\n*STATIC\n*CLOAD\n3,2,-1.\n4,2,-1.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const axisym_buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n3,2,-1.\n4,2,-1.\n*END STEP\n";
    char aniso_material[4096];
    char aniso_stiff_material[4096];
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double omega_iso;
    double omega_aniso;
    double omega_stiff;
    double omega_pre_iso;
    double omega_pre_aniso;
    double lambda_iso;
    double lambda_aniso;
    int t;
    int status;

    EIGEN_REQUIRE(eigen_build_aniso_material(aniso_material,
                                             sizeof(aniso_material), 1.0),
                  "构造二维各向异性材料失败");
    EIGEN_REQUIRE(eigen_build_aniso_material(aniso_stiff_material,
                                             sizeof(aniso_stiff_material),
                                             2.0),
                  "构造二维刚度加倍各向异性材料失败");

    for (t = 0; t < 6; ++t) {
        CcxElementType type = eigen_2d_types[t];
        const char *type_name = ccx_element_type_info(type)->name;

        snprintf(name, sizeof(name), "aniso2d_eigen_iso_%s.inp", type_name);
        EIGEN_REQUIRE(eigen_build_input(type, iso_material, frequency_step,
                                        text, sizeof(text)),
                      "构造二维各向同性模态输入失败");
        status = eigen_run_2d_case(name, text, &model, &spec, &result,
                                   &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        omega_iso = result.omegas[0];
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(name, sizeof(name), "aniso2d_eigen_aniso_%s.inp", type_name);
        EIGEN_REQUIRE(eigen_build_input(type, aniso_material, frequency_step,
                                        text, sizeof(text)),
                      "构造二维各向异性模态输入失败");
        status = eigen_run_2d_case(name, text, &model, &spec, &result,
                                   &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        omega_aniso = result.omegas[0];
        EIGEN_CHECK(eigen_close_enough(omega_aniso, omega_iso, 1.0e-7),
                    "二维各向异性各向同性退化模态频率应与 E、nu 一致");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(name, sizeof(name), "aniso2d_eigen_stiff_%s.inp", type_name);
        EIGEN_REQUIRE(eigen_build_input(type, aniso_stiff_material,
                                        frequency_step, text, sizeof(text)),
                      "构造二维刚度加倍模态输入失败");
        status = eigen_run_2d_case(name, text, &model, &spec, &result,
                                   &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        omega_stiff = result.omegas[0];
        EIGEN_CHECK(eigen_close_enough(omega_stiff,
                                       sqrt(2.0) * omega_iso, 1.0e-6),
                    "二维各向异性刚度加倍应使频率乘以根号二");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 平面完全积分单元：预载模态和屈曲与各向同性退化一致。 */
    {
        CcxElementType type = CCX_ELEMENT_CPE4;

        EIGEN_REQUIRE(eigen_build_input(type, iso_material,
                                        plane_preload_step, text,
                                        sizeof(text)),
                      "构造平面预载模态输入失败");
        status = eigen_run_2d_case("aniso2d_pre_iso.inp", text, &model,
                                   &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        omega_pre_iso = result.omegas[0];
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        EIGEN_REQUIRE(eigen_build_input(type, aniso_material,
                                        plane_preload_step, text,
                                        sizeof(text)),
                      "构造平面各向异性预载模态输入失败");
        status = eigen_run_2d_case("aniso2d_pre_aniso.inp", text, &model,
                                   &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        omega_pre_aniso = result.omegas[0];
        EIGEN_CHECK(eigen_close_enough(omega_pre_aniso, omega_pre_iso,
                                       1.0e-7),
                    "二维各向异性退化预载模态应与各向同性一致");
        EIGEN_CHECK(fabs(omega_pre_aniso - omega_iso) >
                        1.0e-5 * omega_iso,
                    "平面静力预载应改变二维各向异性模态频率");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        EIGEN_REQUIRE(eigen_build_input(type, iso_material,
                                        plane_buckle_step, text,
                                        sizeof(text)),
                      "构造平面屈曲输入失败");
        status = eigen_run_2d_case("aniso2d_buckle_iso.inp", text, &model,
                                   &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.is_buckling, "平面屈曲应返回屈曲结果");
        lambda_iso = result.eigenvalues[0];
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        EIGEN_REQUIRE(eigen_build_input(type, aniso_material,
                                        plane_buckle_step, text,
                                        sizeof(text)),
                      "构造平面各向异性屈曲输入失败");
        status = eigen_run_2d_case("aniso2d_buckle_aniso.inp", text, &model,
                                   &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.is_buckling, "平面各向异性屈曲应返回屈曲结果");
        lambda_aniso = result.eigenvalues[0];
        EIGEN_CHECK(lambda_iso > 0.0 &&
                        eigen_close_enough(lambda_aniso, lambda_iso, 1.0e-7),
                    "二维各向异性退化屈曲因子应与各向同性一致");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 轴对称完全积分单元：预载模态和屈曲与各向同性退化一致。 */
    {
        CcxElementType type = CCX_ELEMENT_CAX4;

        EIGEN_REQUIRE(eigen_build_input(type, iso_material,
                                        axisym_preload_step, text,
                                        sizeof(text)),
                      "构造轴对称预载模态输入失败");
        status = eigen_run_2d_case("aniso2d_axisym_pre_iso.inp", text,
                                   &model, &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        omega_pre_iso = result.omegas[0];
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        EIGEN_REQUIRE(eigen_build_input(type, aniso_material,
                                        axisym_preload_step, text,
                                        sizeof(text)),
                      "构造轴对称各向异性预载模态输入失败");
        status = eigen_run_2d_case("aniso2d_axisym_pre_aniso.inp", text,
                                   &model, &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        omega_pre_aniso = result.omegas[0];
        EIGEN_CHECK(eigen_close_enough(omega_pre_aniso, omega_pre_iso,
                                       1.0e-7),
                    "轴对称各向异性退化预载模态应与各向同性一致");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        EIGEN_REQUIRE(eigen_build_input(type, iso_material,
                                        axisym_buckle_step, text,
                                        sizeof(text)),
                      "构造轴对称屈曲输入失败");
        status = eigen_run_2d_case("aniso2d_axisym_buckle_iso.inp", text,
                                   &model, &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.is_buckling, "轴对称屈曲应返回屈曲结果");
        lambda_iso = result.eigenvalues[0];
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        EIGEN_REQUIRE(eigen_build_input(type, aniso_material,
                                        axisym_buckle_step, text,
                                        sizeof(text)),
                      "构造轴对称各向异性屈曲输入失败");
        status = eigen_run_2d_case("aniso2d_axisym_buckle_aniso.inp", text,
                                   &model, &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.is_buckling, "轴对称各向异性屈曲应返回结果");
        lambda_aniso = result.eigenvalues[0];
        EIGEN_CHECK(lambda_iso > 0.0 &&
                        eigen_close_enough(lambda_aniso, lambda_iso, 1.0e-7),
                    "轴对称各向异性退化屈曲因子应与各向同性一致");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
