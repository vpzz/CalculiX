#include "test_dynamics_common.h"

/*
 * 检查 CAX4R 与 CAX8R 的质量路径和单自由度轴向阶跃动力响应。
 * 矩形轴对称单元 r∈[1,2]、z∈[0,1] 只保留节点 3 轴向自由度，
 * 由单元刚度/质量得到 ω，阶跃力 F=1 的解析位移为 (F/k)(1-cos(ωt))。
 */
void test_axisym_reduced_dynamics(void)
{
    static const double quad_coords[8][3] = {
        {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 1.0, 0.0},
        {1.0, 1.0, 0.0}, {1.5, 0.0, 0.0}, {2.0, 0.5, 0.0},
        {1.5, 1.0, 0.0}, {1.0, 0.5, 0.0}
    };
    struct {
        const char *name;
        const char *type_name;
        const char *nodes;
        const char *element;
        const char *boundary;
        CcxElementType type;
    } cases[2] = {
        {
            "dyn_cax4r.inp", "CAX4R",
            "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n",
            "1,1,2,3,4\n",
            "1,1,2\n2,1,2\n4,1,2\n3,1,1\n",
            CCX_ELEMENT_CAX4R
        },
        {
            "dyn_cax8r.inp", "CAX8R",
            "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
            "5,1.5,0,0\n6,2,0.5,0\n7,1.5,1,0\n8,1,0.5,0\n",
            "1,1,2,3,4,5,6,7,8\n",
            "1,1,2\n2,1,2\n4,1,2\n5,1,2\n6,1,2\n7,1,2\n"
            "8,1,2\n3,1,1\n",
            CCX_ELEMENT_CAX8R
        }
    };
    size_t case_index;

    for (case_index = 0; case_index < 2; ++case_index) {
        CcxSolidGeometry geometry;
        CcxMaterial material;
        CcxError error;
        const CcxElementTypeInfo *info;
        double stiffness[16 * 16];
        double mass[16 * 16];
        double k;
        double m;
        double omega;
        double period;
        double dt;
        double time;
        double analytic_u;
        char text[4096];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        int dof_count;
        int index;
        int status;

        info = ccx_element_type_info(cases[case_index].type);
        DYN_REQUIRE(info != NULL, "轴对称减缩单元类型信息缺失");
        ccx_error_init(&error);
        status = ccx_solid_geometry_init(
            cases[case_index].type, (const double (*)[3])quad_coords,
            info->node_count, 1.0, &geometry, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        memset(&material, 0, sizeof(material));
        snprintf(material.name, sizeof(material.name), "MAT");
        material.young = 1000.0;
        material.poisson = 0.3;
        material.elastic_defined = 1;
        material.density = 2.0;
        material.density_defined = 1;
        dof_count = info->node_count * 2;
        memset(stiffness, 0, sizeof(stiffness));
        memset(mass, 0, sizeof(mass));
        status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_mass(&geometry, &material, mass, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        index = 2 * 2 + 1;
        k = stiffness[index * dof_count + index];
        m = mass[index * dof_count + index];
        omega = sqrt(k / m);
        period = 2.0 * 3.14159265358979323846 / omega;
        dt = period / 1000.0;
        time = 250.0 * dt;
        analytic_u = (1.0 - cos(omega * time)) / k;
        snprintf(text, sizeof(text),
                 "*NODE,NSET=NALL\n%s"
                 "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                 "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
                 "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
                 "*BOUNDARY\n%s"
                 "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n%.17g,%.17g\n"
                 "*CLOAD\n3,2,1.\n"
                 "*NODE PRINT,NSET=NALL\nU,V\n*END STEP\n",
                 cases[case_index].nodes, cases[case_index].type_name,
                 cases[case_index].element, cases[case_index].boundary,
                 dt, time);
        status = run_dyn_case(cases[case_index].name, text, &model, &spec,
                              &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                      result.free_dof_count == 1,
                  "轴对称减缩单元动力模型应只有 1 个自由方程");
        DYN_CHECK(fabs(result.displacements[2 * 3 + 1] - analytic_u) <=
                      2.0e-3 * fabs(analytic_u),
                  "CAX4R/CAX8R 单自由度阶跃动力位移应与解析响应一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查壳节点厚度的动力一致性：均匀节点厚度与等厚截面响应一致，
 * 变厚度响应不同；单自由度壳的双倍厚度阶跃响应与刚度/质量同比例缩放一致。
 */
void test_nodal_thickness_dynamics(void)
{
    static const char *const full_uniform_nodal =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.1\n4,0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,3,0.1\n4,3,0.1\n*END STEP\n";
    static const char *const full_uniform_section =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,3,0.1\n4,3,0.1\n*END STEP\n";
    static const char *const full_variable =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.2\n4,0.2\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,3,0.1\n4,3,0.1\n*END STEP\n";
    static const char *const sdof_prefix =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n";
    static const char *const sdof_boundary =
        "*BOUNDARY\n1,1,6\n2,1,6\n3,1,2\n3,4,6\n4,1,6\n";
    static const char *const sdof_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,3,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double uniform_nodal_value;
    double uniform_section_value;
    double variable_value;
    double response_small;
    double response_large;
    double expected_analytic;
    double nodal_thickness[4];
    double coordinates[4][3];
    double stiffness[24 * 24];
    double mass[24 * 24];
    const CcxSection *section;
    const CcxElement *element;
    const CcxMaterial *material;
    CcxShellGeometry geometry;
    double omega;
    int local_free_dof = 0;
    int status;
    int i;
    int j;
    int thickness_case;

    status = run_dyn_case("dyn_shell_nodal_uniform.inp", full_uniform_nodal,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_dynamic, "壳节点厚度动态结果应标记为动力");
    uniform_nodal_value = result.displacements[2 * 3 + 2];
    DYN_CHECK(result.dynamic_output_count >= 1 &&
                  result.dynamic_displacements != NULL,
              "壳节点厚度动态结果应包含快照");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("dyn_shell_section_uniform.inp",
                          full_uniform_section, &model, &spec, &result,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    uniform_section_value = result.displacements[2 * 3 + 2];
    DYN_CHECK(fabs(uniform_nodal_value - uniform_section_value) <
                  1.0e-10,
              "均匀节点厚度动力响应应与等厚截面一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("dyn_shell_nodal_variable.inp", full_variable,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    variable_value = result.displacements[2 * 3 + 2];
    DYN_CHECK(fabs(variable_value - uniform_section_value) >
                  1.0e-5 * fabs(variable_value),
              "变厚度壳动力响应应不同于名义厚度等厚壳");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (thickness_case = 0; thickness_case < 2; ++thickness_case) {
        char text[4096];
        char name[64];
        double thickness = (thickness_case == 0) ? 0.1 : 0.2;
        size_t used = 0;

        if (!append_format(text, sizeof(text), &used, "%s", sdof_prefix) ||
            !append_format(
                text, sizeof(text), &used,
                "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n"
                "0.5\n*NODAL THICKNESS\n"
                "1,%.17g\n2,%.17g\n3,%.17g\n4,%.17g\n%s%s",
                thickness, thickness, thickness, thickness, sdof_boundary,
                sdof_step)) {
            DYN_CHECK(0, "构造单自由度壳动力输入失败");
            continue;
        }
        snprintf(name, sizeof(name), "dyn_shell_sdof_nodal_%d.inp",
                 thickness_case);
        status = run_dyn_case(name, text, &model, &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        if (thickness_case == 0) {
            response_small = result.displacements[2 * 3 + 2];
            section = &model.sections[0];
            element = &model.elements[0];
            material = &model.materials[section->material_index];
            for (i = 0; i < 4; ++i) {
                ccx_int node_index = element->node_index[i];
                coordinates[i][0] = model.nodes[node_index].xyz[0];
                coordinates[i][1] = model.nodes[node_index].xyz[1];
                coordinates[i][2] = model.nodes[node_index].xyz[2];
                if (node_index == 2) {
                    local_free_dof = i * 6 + 2;
                }
            }
            status = ccx_model_element_nodal_thickness(
                &model, element, nodal_thickness, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometry_init_nodal(
                element->type, (const double (*)[3])coordinates, 4,
                section->area, nodal_thickness, &geometry, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            memset(stiffness, 0, sizeof(stiffness));
            memset(mass, 0, sizeof(mass));
            status = ccx_shell_stiffness(&geometry, material, stiffness,
                                         &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_mass(&geometry, material, mass, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            omega = sqrt(stiffness[local_free_dof * 24 + local_free_dof] /
                         mass[local_free_dof * 24 + local_free_dof]);
            expected_analytic =
                (1.0 / stiffness[local_free_dof * 24 + local_free_dof]) *
                (1.0 - cos(omega * 0.01));
            DYN_CHECK(fabs(response_small - expected_analytic) <=
                          5.0e-4 * fabs(expected_analytic),
                      "单自由度壳节点厚度动力响应应与解析解一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        } else {
            response_large = result.displacements[2 * 3 + 2];
            DYN_CHECK(fabs(response_small - 2.0 * response_large) <=
                          1.0e-9 * fabs(response_small),
                      "双倍厚度壳 K/M 同比缩放时阶跃位移幅值应减半且频率不变");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    (void)j;
}

/*
 * 检查壳截面偏移的动力响应一致性：横向载荷下偏移壳与零偏移壳的中面位移
 * 与转角一致，参考面轴向载荷经偏移耦合产生不同的横向动力响应。
 */
void test_shell_offset_dynamics(void)
{
    static const char *const prefix =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n";
    static const char *const boundary =
        "*BOUNDARY\n1,1,6\n2,1,6\n";
    static const char *const transverse_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,3,0.1\n4,3,0.1\n*END STEP\n";
    static const char *const axial_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,1,0.1\n4,1,0.1\n*END STEP\n";
    double offsets[3] = {0.0, 0.25, -0.25};
    double transverse_w[2] = {0.0, 0.0};
    double transverse_rot[2] = {0.0, 0.0};
    double axial_w[3] = {0.0, 0.0, 0.0};
    int i;

    for (i = 0; i < 2; ++i) {
        char text[4096];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;

        snprintf(text, sizeof(text),
                 "%s*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=%.17g\n"
                 "0.1\n%s%s",
                 prefix, offsets[i], boundary, transverse_step);
        status = run_dyn_case("dyn_offset_transverse.inp", text, &model,
                              &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.is_dynamic, "偏移壳动力结果应标记为动力");
        transverse_w[i] = result.displacements[2 * 3 + 2];
        transverse_rot[i] = result.rotations[2 * 3 + 1];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    DYN_CHECK(fabs(transverse_w[0]) > 1.0e-8,
              "零偏移壳横向动力响应应为非零");
    DYN_CHECK(fabs(transverse_w[1] - transverse_w[0]) <
                  1.0e-10 * fabs(transverse_w[0]),
              "同一横向载荷下偏移壳动力中面位移应与零偏移一致");
    DYN_CHECK(fabs(transverse_rot[1] - transverse_rot[0]) <
                  1.0e-10 * fmax(fabs(transverse_rot[0]), 1.0e-12),
              "同一横向载荷下偏移壳动力转角应与零偏移一致");

    for (i = 0; i < 3; ++i) {
        char text[4096];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;

        snprintf(text, sizeof(text),
                 "%s*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=%.17g\n"
                 "0.1\n%s%s",
                 prefix, offsets[i], boundary, axial_step);
        status = run_dyn_case("dyn_offset_axial.inp", text, &model, &spec,
                              &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        axial_w[i] = result.displacements[2 * 3 + 2];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    DYN_CHECK(fabs(axial_w[0]) < 1.0e-12,
              "零偏移壳参考面轴向动力载荷不应产生横向位移");
    DYN_CHECK(fabs(axial_w[1]) > 1.0e-10 &&
                  fabs(axial_w[1] + axial_w[2]) <
                      1.0e-10 * fabs(axial_w[1]),
              "偏移壳轴向动力载荷应产生正负偏移对称的横向响应");
}

/*
 * 检查壳非零偏移与节点厚度组合在隐式和显式动力路径中的一致性：
 * 均匀节点厚度偏移与阶段23等厚偏移响应一致，变厚度偏移响应有限且不同于
 * 等厚结果。
 */
void test_shell_variable_offset_dynamics(void)
{
    static const char *const prefix =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n";
    static const char *const sections[3] = {
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25\n0.1\n",
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25,"
        "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\n"
        "1,0.1\n2,0.1\n3,0.1\n4,0.1\n",
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25,"
        "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\n"
        "1,0.1\n2,0.1\n3,0.2\n4,0.2\n"
    };
    static const char *const boundary =
        "*BOUNDARY\n1,1,6\n2,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,1,0.1\n4,1,0.1\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0002,0.002\n"
        "*CLOAD\n3,1,0.1\n4,1,0.1\n*END STEP\n";
    const char *const names[3] = {"equal", "nodal_uniform", "nodal_variable"};
    int explicit_flag;
    int s;

    for (explicit_flag = 0; explicit_flag < 2; ++explicit_flag) {
        double displacement[3] = {0.0, 0.0, 0.0};
        double lateral[3] = {0.0, 0.0, 0.0};
        for (s = 0; s < 3; ++s) {
            char text[4096];
            char name[128];
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxStaticResult result;
            CcxError error;
            int status;

            snprintf(text, sizeof(text), "%s%s%s%s", prefix, sections[s],
                     boundary,
                     explicit_flag ? explicit_step : implicit_step);
            snprintf(name, sizeof(name),
                     "dyn_offset_shell_nodal_%s_%s.inp", names[s],
                     explicit_flag ? "explicit" : "implicit");
            status = run_dyn_case(name, text, &model, &spec, &result, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            DYN_REQUIRE(result.is_dynamic, "壳偏移节点厚度动力结果应标记为动力");
            DYN_CHECK((explicit_flag != 0) == (result.is_explicit != 0),
                      "壳偏移节点厚度隐式/显式动力标志应正确");
            displacement[s] = result.displacements[2 * 3 + 0];
            lateral[s] = result.displacements[2 * 3 + 2];
            DYN_CHECK(isfinite(displacement[s]) && isfinite(lateral[s]),
                      "壳偏移节点厚度动力响应应为有限数");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        DYN_CHECK(fabs(displacement[0]) > 1.0e-9,
                  "壳偏移动力轴向响应应为非零");
        DYN_CHECK(fabs(displacement[1] - displacement[0]) <
                      1.0e-8 * fmax(fabs(displacement[0]), 1.0e-12) &&
                      fabs(lateral[1] - lateral[0]) <
                          1.0e-8 * fmax(fabs(lateral[0]), 1.0e-12),
                  "均匀节点厚度偏移壳动力响应应与阶段23等厚偏移一致");
        DYN_CHECK(fabs(displacement[2] - displacement[0]) >
                          1.0e-6 * fmax(fabs(displacement[0]), 1.0e-12) ||
                      fabs(lateral[2] - lateral[0]) >
                          1.0e-6 * fmax(fabs(lateral[0]), 1.0e-12),
                  "变厚度偏移壳动力响应应不同于等厚偏移结果");
    }
}

/*
 * 检查梁截面偏移在隐式和显式动力路径中与变换关系一致：同一重心横向载荷下
 * 偏移梁参考轴横向位移与转角应与零偏移梁一致。
 */
void test_beam_offset_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n3,0,0,1\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,"
        "OFFSET1=%.17g,OFFSET2=%.17g\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,1,0.1\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0002,0.002\n"
        "*CLOAD\n3,1,0.1\n*END STEP\n";
    double offsets[2][2] = {{0.0, 0.0}, {0.25, 0.0}};
    int explicit_flag;

    for (explicit_flag = 0; explicit_flag < 2; ++explicit_flag) {
        double displacement[2] = {0.0, 0.0};
        double rotation[2] = {0.0, 0.0};
        int i;

        for (i = 0; i < 2; ++i) {
            char text[4096];
            char header[2048];
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxStaticResult result;
            CcxError error;
            int status;

            snprintf(header, sizeof(header), prefix, offsets[i][0],
                     offsets[i][1]);
            snprintf(text, sizeof(text), "%s%s", header,
                     explicit_flag ? explicit_step : implicit_step);
            status = run_dyn_case(
                explicit_flag ? "dyn_offset_beam_explicit.inp"
                              : "dyn_offset_beam_implicit.inp",
                text, &model, &spec, &result, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            DYN_REQUIRE(result.is_dynamic, "偏移梁动力结果应标记为动力");
            DYN_CHECK((explicit_flag != 0) == (result.is_explicit != 0),
                      "偏移梁隐式/显式动力标志应正确");
            displacement[i] = result.displacements[2 * 3 + 0];
            rotation[i] = result.rotations[2 * 3 + 1];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        DYN_CHECK(fabs(displacement[0]) > 1.0e-8,
                  "零偏移梁动力横向响应应为非零");
        DYN_CHECK(fabs(displacement[1] - displacement[0]) <
                      1.0e-8 * fabs(displacement[0]),
                  "同一重心横向载荷下偏移梁动力横向位移应与零偏移一致");
        DYN_CHECK(fabs(rotation[1] - rotation[0]) <
                      1.0e-8 * fmax(fabs(rotation[0]), 1.0e-12),
                  "同一重心横向载荷下偏移梁动力转角应与零偏移一致");
    }
}

/*
 * 检查 PIPE/BOX 梁截面非零偏移在隐式和显式动力路径中的变换一致性：
 * 在重心轴施加横向载荷时，偏移梁重心横向位移与转角应与同截面零偏移一致。
 */
void test_beam_pipe_box_offset_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n3,0,0,1\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,%s"
        "*BOUNDARY\n1,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n3,1,0.1\n3,6,%.17g\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0002,0.002\n"
        "*CLOAD\n3,1,0.1\n3,6,%.17g\n*END STEP\n";
    static const char *const sections[4] = {
        "SECTION=PIPE,OFFSET1=0.,OFFSET2=0.\n0.05,0.01\n1.,0.,0.\n",
        "SECTION=PIPE,OFFSET1=0.25,OFFSET2=0.2\n0.05,0.01\n"
        "1.,0.,0.\n",
        "SECTION=BOX,OFFSET1=0.,OFFSET2=0.\n"
        "0.1,0.08,0.01,0.012,0.009,0.011\n1.,0.,0.\n",
        "SECTION=BOX,OFFSET1=-0.15,OFFSET2=0.2\n"
        "0.1,0.08,0.01,0.012,0.009,0.011\n1.,0.,0.\n"
    };
    double offset2_dim[2] = {0.1, 0.08};
    double offset2_values[2] = {0.2, 0.2};
    int section_index;
    int explicit_flag;
    int variant;

    for (section_index = 0; section_index < 2; ++section_index) {
        double r2 = -offset2_values[section_index] *
                    offset2_dim[section_index];
        for (explicit_flag = 0; explicit_flag < 2; ++explicit_flag) {
            double centroid_lateral[2] = {0.0, 0.0};
            double rotation[2] = {0.0, 0.0};
            for (variant = 0; variant < 2; ++variant) {
                char text[4096];
                char header[2048];
                char step[1024];
                CcxModel model;
                CcxAnalysisSpec spec;
                CcxStaticResult result;
                CcxError error;
                int status;
                double local_r2 = (variant == 0) ? 0.0 : r2;

                snprintf(step, sizeof(step),
                         explicit_flag ? explicit_step : implicit_step,
                         -0.1 * local_r2);
                snprintf(header, sizeof(header), prefix,
                         sections[section_index * 2 + variant]);
                snprintf(text, sizeof(text), "%s%s", header, step);
                status = run_dyn_case(
                    explicit_flag ? "dyn_pipe_box_offset_explicit.inp"
                                  : "dyn_pipe_box_offset_implicit.inp",
                    text, &model, &spec, &result, &error);
                DYN_REQUIRE(status == CCX_OK, error.message);
                DYN_REQUIRE(result.is_dynamic,
                            "PIPE/BOX 偏移梁动力结果应标记为动力");
                DYN_CHECK((explicit_flag != 0) == (result.is_explicit != 0),
                          "PIPE/BOX 偏移梁隐式/显式动力标志应正确");
                centroid_lateral[variant] =
                    result.displacements[2 * 3 + 0] -
                    local_r2 * result.rotations[2 * 3 + 2];
                rotation[variant] = result.rotations[2 * 3 + 1];
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
            DYN_CHECK(fabs(centroid_lateral[0]) > 1.0e-9,
                      "PIPE/BOX 零偏移梁动力横向响应应为非零");
            DYN_CHECK(fabs(centroid_lateral[1] - centroid_lateral[0]) <
                          1.0e-7 * fmax(fabs(centroid_lateral[0]), 1.0e-12),
                      "PIPE/BOX 偏移梁动力重心横向位移应与零偏移一致");
            DYN_CHECK(fabs(rotation[1] - rotation[0]) <
                          1.0e-7 * fmax(fabs(rotation[0]), 1.0e-12),
                      "PIPE/BOX 偏移梁动力转角应与零偏移一致");
        }
    }
}

/*
 * 检查 *RIGID BODY 在隐式动力学中的解析响应、预载路径、质量投影一致性和
 * ROT/NT 输出，并验证显式动力学明确拒绝。
 * 两根竖向桁架与刚性体组成等效单/双自由度系统：两桁架 k=100，
 * 顶部节点质量各 1/3，REF_z 等效质量 2/3、刚度 200（omega^2=300），
 * ROT_y 等效质量 4/3、刚度 200（omega^2=150）。
 */
void test_rigid_body_dynamics(void)
{
    static const char *const sdof_base =
        "*NODE\n"
        "1,0,0,0\n2,2,0,0\n3,0,0,1\n4,2,0,1\n5,1,0,0\n6,10,20,30\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,3\n2,2,4\n"
        "*NSET,NSET=RIGID\n3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,2\n6,1,3\n"
        "*RIGID BODY,NSET=RIGID,REF NODE=5,ROT NODE=6\n";
    static const char *const two_dof_base =
        "*NODE\n"
        "1,0,0,0\n2,2,0,0\n3,0,0,1\n4,2,0,1\n5,1,0,0\n6,10,20,30\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,3\n2,2,4\n"
        "*NSET,NSET=RIGID\n3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,2\n6,1,1\n6,3,3\n"
        "*RIGID BODY,NSET=RIGID,REF NODE=5,ROT NODE=6\n";
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double expected;
    double frd_disp[18];
    double frd_rot[18];
    double frd_temp[6];
    double dat_rot[18];
    double dat_temp[6];
    ccx_int node5;
    ccx_int node6;
    ccx_int node3;
    ccx_int node4;
    int status;
    size_t i;

    /* 单自由度自由振动：初始速度 1，u(t)=sin(omega*t)/omega。 */
    snprintf(text, sizeof(text),
             "%s"
             "*INITIAL CONDITIONS,TYPE=VELOCITY\n"
             "3,3,1.\n4,3,1.\n5,3,1.\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.1\n"
             "*NODE PRINT\nU\n*END STEP\n",
             sdof_base);
    status = run_dyn_case("rb_rigid_dyn_free.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.free_dof_count == 1 && result.is_dynamic &&
                  !result.is_explicit,
              "刚性体单自由度模型应只有一个隐式动力自由方程");
    omega = sqrt(300.0);
    expected = sin(omega * 0.1) / omega;
    node5 = ccx_model_find_node(&model, 5);
    DYN_CHECK(fabs(result.displacements[node5 * 3 + 2] - expected) <=
                  1.0e-3 * fabs(expected),
              "刚性体自由振动位移应与解析 sin(omega*t)/omega 一致");
    for (i = 1; i <= 3; ++i) {
        ccx_int node = ccx_model_find_node(&model, (ccx_int)i);
        if (i == 1 || i == 2) {
            continue;
        }
        DYN_CHECK(fabs(result.displacements[node * 3 + 2] -
                       result.displacements[node5 * 3 + 2]) < 1.0e-10,
                  "刚性体从节点位移应等于 REF 节点位移");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 静力预载后接隐式动力：初始位移 0.1，u(t)=0.1*cos(omega*t)。 */
    snprintf(text, sizeof(text),
             "%s"
             "*STEP\n*STATIC\n*CLOAD\n5,3,20.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.1\n"
             "*NODE PRINT\nU\n*END STEP\n",
             sdof_base);
    status = run_dyn_case("rb_rigid_dyn_preload.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.has_preload && result.free_dof_count == 1,
              "刚性体静力预载后应形成隐式动力预载路径");
    expected = 0.1 * cos(omega * 0.1);
    node5 = ccx_model_find_node(&model, 5);
    DYN_CHECK(fabs(result.displacements[node5 * 3 + 2] - expected) <=
                  2.0e-3 * fabs(expected),
              "刚性体预载后自由振动位移应与 0.1*cos(omega*t) 一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 双自由度预载转动响应及 ROT/NT 输出：ROT_y 初始 0.2，omega^2=150。 */
    snprintf(text, sizeof(text),
             "%s"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\n6,25.\n"
             "*STEP\n*STATIC\n*CLOAD\n6,2,40.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.1\n"
             "*NODE FILE\nU,ROT,NT\n*NODE PRINT\nU,ROT,NT\n"
             "*END STEP\n",
             two_dof_base);
    status = run_dyn_case("rb_rigid_dyn_rot.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.free_dof_count == 2 && spec.node_file_rot &&
                  spec.node_file_nt && spec.node_print_rot &&
                  spec.node_print_nt,
              "刚性体双自由度预载动力应保留两个自由方程并登记 ROT/NT 输出");
    node3 = ccx_model_find_node(&model, 3);
    node4 = ccx_model_find_node(&model, 4);
    node5 = ccx_model_find_node(&model, 5);
    node6 = ccx_model_find_node(&model, 6);
    expected = 0.2 * cos(sqrt(150.0) * 0.1);
    DYN_CHECK(fabs(result.displacements[node6 * 3 + 1] - expected) <=
                  2.0e-3 * fabs(expected),
              "ROT NODE 广义转角应满足 0.2*cos(sqrt(150)*t)");
    DYN_CHECK(fabs(result.displacements[node3 * 3 + 2] - expected) <
                  2.0e-3 * fabs(expected) &&
                  fabs(result.displacements[node4 * 3 + 2] + expected) <
                      2.0e-3 * fabs(expected) &&
                  fabs(result.displacements[node5 * 3 + 2]) < 1.0e-10,
              "刚性体从节点位移应符合 u=u_ref+theta×r 且 REF_z 保持为零");
    snprintf(base, sizeof(base), "%s/rb_rigid_dyn_rot", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path, "rotations (rotx,roty,rotz)") &&
                  file_contains(dat_path, "temperatures for set ALL and time"),
              "刚性体动力 DAT 应包含 ROT 与 NT 输出块");
    DYN_REQUIRE(read_frd_last_block(frd_path, "DISP", &model, 3, frd_disp),
                "刚性体动力 FRD 应包含 DISP 块");
    DYN_CHECK(fabs(frd_disp[node6 * 3 + 1] - expected) <=
                  2.0e-3 * fabs(expected) &&
                  fabs(frd_disp[node3 * 3 + 2] - expected) <=
                      2.0e-3 * fabs(expected),
              "FRD 位移输出应在 ROT NODE 写出广义转角并在从节点写出刚性位移");
    DYN_REQUIRE(read_frd_last_block(frd_path, "ROT", &model, 3, frd_rot),
                "刚性体动力 FRD 应包含 ROT 块");
    for (i = 0; i < (size_t)model.node_count * 3; ++i) {
        DYN_CHECK(fabs(frd_rot[i]) < 1.0e-12,
                  "实体刚性体模型没有物理转动自由度，ROT 输出应为零");
    }
    DYN_REQUIRE(read_frd_last_block(frd_path, "NDTEMP", &model, 1, frd_temp),
                "刚性体动力 FRD 应包含 NDTEMP 块");
    DYN_CHECK(fabs(frd_temp[node6] - 25.0) < 1.0e-6 &&
                  fabs(frd_temp[node5]) < 1.0e-12,
              "刚性体动力 FRD 温度应取节点初始温度并覆盖主节点");
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "rotations (rotx",
                                          &model, 3, dat_rot),
                "刚性体动力 DAT 应包含节点转角数据");
    for (i = 0; i < (size_t)model.node_count * 3; ++i) {
        DYN_CHECK(fabs(dat_rot[i]) < 1.0e-12,
                  "实体刚性体 DAT 的 ROT 数据应为零");
    }
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "temperatures for set",
                                          &model, 1, dat_temp),
                "刚性体动力 DAT 应包含节点温度数据");
    DYN_CHECK(fabs(dat_temp[node6] - 25.0) < 1.0e-6 &&
                  fabs(dat_temp[node5]) < 1.0e-12,
              "刚性体动力 DAT 温度应覆盖 ROT NODE 主节点");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式动力学与刚性体组合应明确报错。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*END STEP\n",
             sdof_base);
    status = run_dyn_case("rb_rigid_dyn_explicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "显式") != NULL,
              "刚性体与显式动力学组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查梁/壳转动节点刚性体的隐式动力与预载响应解析解。
 */
void test_rigid_body_rotational_dynamics(void)
{
    static const char *const beam_base =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,0,0\n4,10,20,30\n"
        "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
        "*NSET,NSET=TIP\n2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n3,2,3\n4,1,3\n"
        "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n";
    static const char *const shell_base =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,0,0,0\n6,0,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,6\n"
        "*NSET,NSET=ALLS\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
        "*BOUNDARY\n5,1,3\n6,2,3\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double expected;
    ccx_int ref;
    ccx_int rot;
    ccx_int node1;
    ccx_int node3;
    ccx_int node4;
    int status;

    /* B31 轴向单自由度：ω²=3E/(ρL²)=300，预载 u0=FL/(EA)=1。 */
    snprintf(text, sizeof(text),
             "%s"
             "*STEP\n*STATIC\n*CLOAD\n3,1,1.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.1\n*END STEP\n",
             beam_base);
    status = run_dyn_case("rb_rot_dyn_beam_axial.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.free_dof_count == 1,
              "梁轴向刚性体动力模型应只有一个隐式自由方程");
    omega = sqrt(3.0 * 100.0 / (1.0 * 1.0));
    expected = cos(omega * 0.1);
    ref = ccx_model_find_node(&model, 3);
    {
        ccx_int tip = ccx_model_find_node(&model, 2);

        DYN_CHECK(fabs(result.displacements[ref * 3 + 0] - expected) <=
                      2.0e-3 * fabs(expected),
                  "梁刚性体轴向预载自由振动应满足 cos(sqrt(300)*t)");
        DYN_CHECK(fabs(result.displacements[tip * 3 + 0] -
                       result.displacements[ref * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[tip * 3 + 0]) < 1.0e-10,
                  "梁从节点位移应等于 REF 平移且转角受约束为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳纯刚体转动单自由度：预载 q0=M/k=0.01，ω²=k/M_eff。 */
    snprintf(text, sizeof(text),
             "%s"
             "*STEP\n*STATIC\n*CLOAD\n6,1,1.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.1\n*END STEP\n",
             shell_base);
    status = run_dyn_case("rb_rot_dyn_shell_rot.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.free_dof_count == 1,
              "壳纯刚体转动动力模型应只有一个隐式自由方程");
    {
        double mass = 2.0 * 0.1 / 3.0 + 2.0 * 0.001 / 12.0;
        double q0 = 1.0 / 100.0;

        omega = sqrt(100.0 / mass);
        expected = q0 * cos(omega * 0.1);
        rot = ccx_model_find_node(&model, 6);
        node1 = ccx_model_find_node(&model, 1);
        node3 = ccx_model_find_node(&model, 3);
        node4 = ccx_model_find_node(&model, 4);
        DYN_CHECK(fabs(result.displacements[rot * 3 + 0] - expected) <=
                      3.0e-3 * fabs(expected),
                  "壳刚体转动预载自由振动应满足 q0*cos(sqrt(k/M)*t)");
        DYN_CHECK(fabs(result.displacements[node1 * 3 + 2]) < 1.0e-10 &&
                      fabs(result.displacements[node3 * 3 + 2] -
                           result.displacements[rot * 3 + 0]) < 1.0e-10 &&
                      fabs(result.displacements[node4 * 3 + 2] -
                           result.displacements[rot * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[node3 * 3 + 0] -
                           result.displacements[rot * 3 + 0]) < 1.0e-10,
                  "壳刚体转动动力位移与转角应等于广义转角乘 r");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 带梁转动节点的显式动力仍应明确拒绝。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*END STEP\n",
             beam_base);
    status = run_dyn_case("rb_rot_dyn_explicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "显式") != NULL,
              "梁转动节点刚性体与显式动力学组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

