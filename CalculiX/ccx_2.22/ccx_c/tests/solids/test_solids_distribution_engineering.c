#include "test_solids_common.h"

/*
 * 检查分布方向逐单元选择在线性静力、重叠单元集优先级、额外旋转和温度
 * 相关材料场景下与直接 *ORIENTATION 截面模型一致。
 */
void test_distribution_static_inputs(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E2\n2,5,6,7,8,9,10,11,12\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*NSET,NSET=TOP\n9,10,11,12\n"
        "*ELSET,ELSET=EALL\n1,2\n";
    static const char *const material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n";
    static const char *const boundary_load =
        "*BOUNDARY\nBOT,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "9,3,0.25\n10,3,0.25\n11,3,0.25\n12,3,0.25\n*END STEP\n";
    static const char *const direct_sections =
        "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n"
        "*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL,ORIENTATION=OR1\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL,ORIENTATION=OR2\n";
    static const char *const distribution_section =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "E2,0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const direct_sections_swapped =
        "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n"
        "*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL,ORIENTATION=OR2\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL,ORIENTATION=OR1\n";
    static const char *const uniform_direct =
        "*ORIENTATION,NAME=OR\n"
        "0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const uniform_distribution =
        "*DISTRIBUTION,NAME=DI\n"
        ",0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const overlap_direct_identity =
        "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const overlap_last_wins =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "E1,0.,0.,1.,1.,0.,0.\n"
        "EALL,1.,0.,0.,0.,1.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const overlap_reverse_last_wins =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,1.,0.,0.,0.,1.,0.\n"
        "E1,0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const rotated_direct =
        "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n3,90.\n"
        "*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n3,90.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL,ORIENTATION=OR1\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL,ORIENTATION=OR2\n";
    static const char *const rotated_distribution =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "E2,0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n3,90.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const temperature_material =
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,200.\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600,100.\n"
        "2000,600,4000,400,500,6000,800,1000,1200,300.\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double max_diff;
    int status;

    /* 单截面分布方向逐单元覆盖与两个直接方向截面的结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             direct_sections, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_direct_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             distribution_section, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_static.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(model.distribution_count == 1 &&
                    model.distributions[0].entry_count == 1 &&
                    model.orientation_count == 1 &&
                    model.orientations[0].distribution_index == 0,
                "静力输入应保存分布方向和逐单元覆盖");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "分布方向逐单元覆盖静力结果应与直接方向截面一致");
    SOLID_CHECK(fabs(result.displacements[8 * 3 + 2] -
                     reference.displacements[8 * 3 + 2]) < 1.0e-12,
                "分布方向顶部 z 位移应与直接方向参考一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 均匀分布方向与直接方向结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             uniform_direct, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_uniform_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             uniform_distribution, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_uniform.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "均匀分布方向静力结果应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多个覆盖单元集命中同一单元时按输入顺序后出现者优先。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             overlap_direct_identity, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_overlap_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             overlap_last_wins, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_overlap.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "重叠覆盖单元集应以后输入的覆盖行为准");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 反向覆盖顺序：E1 先被 EALL 覆盖，再被后出现的 E1 覆盖回 OR2 方向。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             direct_sections_swapped, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_overlap2_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             overlap_reverse_last_wins, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_overlap2.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "覆盖顺序中后出现的 E1 应覆盖先出现的 EALL");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 分布引用方向带额外旋转时与各截面的直接旋转方向一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rotated_direct, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_rot_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rotated_distribution, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_rot.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "分布引用方向额外旋转静力结果应与直接旋转方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度相关矩阵与分布方向组合。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, temperature_material,
             direct_sections, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_temp_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, temperature_material,
             distribution_section, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_temp.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "温度相关矩阵与分布方向组合应与直接方向截面一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查分布方向覆盖行给出的正交基用于全部三维实体类型时，与直接方向定义
 * 得到的 90 度旋转正交各向异性刚度一致。
 */
void test_distribution_all_solid_types(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double ortho_constants[9] = {
        1000.0, 300.0, 2000.0, 200.0, 250.0, 3000.0,
        400.0, 500.0, 600.0
    };
    static const double swapped_constants[9] = {
        2000.0, 300.0, 1000.0, 250.0, 200.0, 3000.0,
        400.0, 600.0, 500.0
    };
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxMaterial ortho_material;
    CcxMaterial swapped_material;
    CcxError error;
    double axes[9];
    int t;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_solid_case("distribution_types.inp", input, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_model_orientation_axes_for_element(
        &model, model.sections[0].orientation_index, 1, axes, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(axes[3] - 1.0) < 1.0e-12 &&
                    fabs(axes[1] + 1.0) < 1.0e-12 &&
                    fabs(axes[8] - 1.0) < 1.0e-12,
                "分布覆盖方向应对全部实体类型返回统一旋转正交基");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    status = build_orientation_probe_material(&ortho_material,
                                              ortho_constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = build_orientation_probe_material(&swapped_material,
                                              swapped_constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidGeometry rotated_geometry;
        double *k_reference;
        double *k_rotated;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        status = create_anisotropic_test_geometry(types[t], &geometry,
                                                  &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_reference = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_reference));
        k_rotated = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_rotated));
        SOLID_REQUIRE(k_reference != NULL && k_rotated != NULL,
                      "分配分布方向全类型刚度数组失败");
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry, &ortho_material,
                                     k_rotated, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &swapped_material,
                                     k_reference, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_reference[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_reference[i]) > max_value) {
                max_value = fabs(k_reference[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "分布方向正交基应使全部三维实体类型刚度与直接旋转材料一致");
        free(k_reference);
        free(k_rotated);
    }
}

/*
 * 检查工程常数线弹性在线性静力与温度相关路径中的解析单轴/剪切响应：
 * 单轴应力下应变按工程常数柔度给出、简单剪切按 G13、初始温度插值缩放
 * 刚度、分布方向与直接方向一致、打印请求可被接受，以及 NLGEOM 组合拒绝。
 */
void test_engineering_static_inputs(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*NSET,NSET=TOP\n5,6,7,8\n";
    static const char *const engineering_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";
    static const char *const engineering_material_only =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.\n";
    static const char *const uniaxial_constraints =
        "*BOUNDARY\n"
        "1,1,3\n2,2,3\n3,3,3\n4,3,3\n";
    static const char *const uniaxial_load =
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const shear_constraints =
        "*BOUNDARY\n"
        "BOT,1,3\n5,2,3\n6,2,3\n7,2,3\n8,2,3\n";
    static const char *const shear_load =
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,1,0.75\n6,1,0.75\n7,1,0.75\n8,1,0.75\n*END STEP\n";
    static const char *const temperature_material =
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,200.\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.,100.\n"
        "2000.,4000.,6000.,0.2,0.1,0.15,800.,1000.\n"
        "1200.,300.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";
    static const char *const direct_orientation =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const distribution_orientation =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const nlgeom_load =
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxModel reference_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double rx;
    double ry;
    double rz;
    int i;
    int status;
    double max_diff;

    /* 单轴拉伸：εxx=-ν13/E1*σzz、εyy=-ν23/E2*σzz、εzz=σzz/E3。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, engineering_material,
             uniaxial_constraints, uniaxial_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_uniaxial.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
                    spec.el_print_s == 1 && spec.el_print_e == 1 &&
                    spec.node_print_u == 1 && spec.node_print_rf == 1,
                "工程常数输入应解析并接受应力、应变和位移打印请求");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        double x = (i == 1 || i == 2 || i == 5 || i == 6) ? 1.0 : 0.0;
        double y = (i == 2 || i == 3 || i == 6 || i == 7) ? 1.0 : 0.0;
        double z = (i >= 4) ? 1.0 : 0.0;
        SOLID_CHECK(fabs(result.displacements[i * 3] + 0.0003 * x) <
                        1.0e-10,
                    "工程常数单轴拉伸 x 位移应为 -nu13/E1*sigma*x");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 1] + 0.000225 * y) <
                        1.0e-10,
                    "工程常数单轴拉伸 y 位移应为 -nu23/E2*sigma*y");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] - 0.001 * z) <
                        1.0e-10,
                    "工程常数单轴拉伸 z 位移应为 sigma/E3*z");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 1]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 3]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 4]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 5]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 2] - 3.0) < 1.0e-7,
                    "工程常数单轴拉伸应力应为仅 sigma_zz=3");
        SOLID_CHECK(fabs(result.element_strain[i * 6] + 0.0003) < 1.0e-9 &&
                        fabs(result.element_strain[i * 6 + 1] + 0.000225) <
                            1.0e-9 &&
                        fabs(result.element_strain[i * 6 + 2] - 0.001) < 1.0e-9,
                    "工程常数单轴拉伸应变应等于工程常数柔度乘应力");
    }
    rx = 0.0;
    ry = 0.0;
    rz = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        rx += result.reactions[i * 3];
        ry += result.reactions[i * 3 + 1];
        rz += result.reactions[i * 3 + 2];
    }
    SOLID_CHECK(fabs(rx) < 1.0e-7 && fabs(ry) < 1.0e-7 &&
                    fabs(rz + 3.0) < 1.0e-7 &&
                    result.max_free_residual < 1.0e-8,
                "工程常数单轴拉伸总反力应平衡外力且自由残差为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 简单剪切：顶面 x 载荷，γxz=τ/G13=3/500=0.006，无其他应力。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, engineering_material,
             shear_constraints, shear_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_shear.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3] - 0.006) < 1.0e-9 &&
                        fabs(result.displacements[i * 3 + 1]) < 1.0e-12 &&
                        fabs(result.displacements[i * 3 + 2]) < 1.0e-12,
                    "工程常数简单剪切顶面 x 位移应为 tau/G13");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 4] - 3.0) < 1.0e-7 &&
                        fabs(result.element_stress[i * 6]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 1]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 2]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 3]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 5]) < 1.0e-8,
                    "工程常数简单剪切仅应产生 sigma_xz=3");
    }
    rx = 0.0;
    ry = 0.0;
    rz = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        rx += result.reactions[i * 3];
        ry += result.reactions[i * 3 + 1];
        rz += result.reactions[i * 3 + 2];
    }
    SOLID_CHECK(fabs(rx + 3.0) < 1.0e-7 && fabs(ry) < 1.0e-7 &&
                    fabs(rz) < 1.0e-7,
                "工程常数简单剪切总反力应平衡外力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 初始温度 200 时两温度点线性插值使刚度放大 1.5 倍。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, temperature_material,
             uniaxial_constraints, uniaxial_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_temperature.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.displacements[4 * 3 + 2] - 0.0006666666666666666) <
                    1.0e-10,
                "工程常数温度插值刚度放大 1.5 倍时 z 位移应缩小为 2/3");
    SOLID_CHECK(fabs(result.element_stress[2] - 3.0) < 1.0e-7,
                "工程常数温度插值单轴应力应保持 3");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 工程常数与分布方向组合应与直接方向截面结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s%s", prefix,
             engineering_material_only, direct_orientation,
             uniaxial_constraints, uniaxial_load);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("engineering_orient_ref.inp", text,
                              &reference_model, &reference_spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&reference_model, &reference_spec,
                                &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix,
             engineering_material_only, distribution_orientation,
             uniaxial_constraints);
    {
        size_t used = strlen(text);
        snprintf(text + used, sizeof(text) - used, "%s", uniaxial_load);
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_dist.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "工程常数与分布方向组合静力结果应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&model);
    ccx_model_free(&reference_model);

    /* 工程常数与 NLGEOM 组合仍应在分析入口明确拒绝。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, engineering_material,
             uniaxial_constraints, nlgeom_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_nlgeom.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "非线性") != NULL,
                "工程常数线弹性与 NLGEOM 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查工程常数材料用于全部三维实体类型时的刚度矩阵与等价正交各向异性
 * 材料一致（含 C3D8R 沙漏刚度），并验证带方向旋转的一致性。
 */
void test_engineering_all_solid_types(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double engineering[9] = {
        1000.0, 2000.0, 3000.0, 0.2, 0.1, 0.15, 400.0, 500.0, 600.0
    };
    static const double equivalent_ortho[9] = {
        1152.6990754548165, 530.8678795108858, 2314.345362362064,
        465.2549955263943, 679.9880703847302, 3292.5738144944826,
        400.0, 500.0, 600.0
    };
    static const double swap_xy_axes[9] = {
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    };
    CcxMaterial engineering_material;
    CcxMaterial ortho_material;
    CcxError error;
    int t;
    int status;

    ccx_error_init(&error);
    status = build_engineering_probe_material(&engineering_material,
                                              engineering, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = build_orientation_probe_material(&ortho_material,
                                              equivalent_ortho, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidGeometry rotated_geometry;
        double *k_engineering;
        double *k_ortho;
        double *k_rotated;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        status = create_anisotropic_test_geometry(types[t], &geometry,
                                                  &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_engineering = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_engineering));
        k_ortho = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_ortho));
        k_rotated = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_rotated));
        SOLID_REQUIRE(k_engineering != NULL && k_ortho != NULL &&
                          k_rotated != NULL,
                      "分配工程常数实体刚度数组失败");
        status = ccx_solid_stiffness(&geometry, &engineering_material,
                                     k_engineering, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &ortho_material, k_ortho,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, swap_xy_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry,
                                     &engineering_material, k_rotated,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_engineering[i] - k_ortho[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ortho[i]) > max_value) {
                max_value = fabs(k_ortho[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "全部三维实体类型的工程常数刚度应与等价正交各向异性一致");
        max_diff = 0.0;
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_engineering[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
        }
        SOLID_CHECK(max_diff > 1.0e-6 * (1.0 + max_value),
                    "工程常数方向旋转应改变各向异性实体刚度");
        if (types[t] == CCX_ELEMENT_C3D8R) {
            double *h_engineering = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count,
                sizeof(*h_engineering));
            double *h_ortho = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*h_ortho));
            SOLID_REQUIRE(h_engineering != NULL && h_ortho != NULL,
                          "分配工程常数沙漏刚度数组失败");
            status = ccx_solid_hourglass_stiffness(
                &geometry, &engineering_material, h_engineering, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_hourglass_stiffness(
                &geometry, &ortho_material, h_ortho, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            max_diff = 0.0;
            for (i = 0; i < dof_count * dof_count; ++i) {
                double diff = fabs(h_engineering[i] - h_ortho[i]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
            }
            SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                        "C3D8R 工程常数沙漏刚度应与等价正交各向异性一致");
            free(h_engineering);
            free(h_ortho);
        }
        free(k_engineering);
        free(k_ortho);
        free(k_rotated);
    }
}

