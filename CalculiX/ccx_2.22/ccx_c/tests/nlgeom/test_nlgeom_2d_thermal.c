#include "test_nlgeom_common.h"

/*
 * 计算平面应变自由热膨胀下总面内伸长对应的位移缩放因子。
 * eps_th：热应变 alpha*deltaT；nu：泊松比。
 * 返回值：总面内伸长 F_x-1；按旧程序总拉格朗日热弹性约定由 Sxx=0 与
 * Fzz=1 求解机械厚度应变 E_m,zz 后得到 W_x 与总 F_x。
 */
static double nl_t_plane_strain_scale(double eps_th, double nu)
{
    double em_zz = 0.5 * ((1.0 - eps_th) * (1.0 - eps_th) - 1.0);
    double em_xx = -nu * em_zz;
    double w_x = sqrt(1.0 + 2.0 * em_xx);

    return w_x + eps_th - 1.0;
}

/*
 * 构造单单元二维几何非线性热膨胀输入文本。
 * buffer、size：输出缓冲区与容量；mesh：单元网格文本；section：厚度行；
 * boundary：边界数据行；material：材料块文本；initial、target：初始与目标温度。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int nl_t_build_input(char *buffer, size_t size, const char *mesh,
                            const char *section, const char *boundary,
                            const char *material, double initial,
                            double target)
{
    int n = snprintf(
        buffer, size,
        "%s%s*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,%.17g\n"
        "*BOUNDARY\n%s"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*TEMPERATURE\nNALL,%.17g\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=E\nS,E,ME\n*END STEP\n",
        mesh, material, section, initial, boundary, target);
    return n >= 0 && (size_t)n < size;
}

/*
 * 测试全部 16 种二维实体在 NLGEOM 下的自由热膨胀解析解、应力和机械应变：
 * CPE 平面应变总面内伸长按旧程序 F-thermal stretch 约定，CPS 平面应力与
 * CAX 轴对称自由膨胀总伸长为 1+alpha*deltaT，热应力为零；平面应变环向约束
 * 产生解析 zz 应力与机械应变。最后运行完全固定平面应力与轴对称热应力解析、
 * 温度相关 E/alpha 比较以及不支持组合拒绝和 ME DAT 输出。
 */
void test_2d_nlgeom_thermal_analytical(void)
{
    const double eps = 1.0e-5 * 200.0;
    const double nu = 0.3;
    const double seal = nl_t_plane_strain_scale(eps, nu);
    const double lambda = 1000.0 * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
    const double shear = 1000.0 / (2.0 * (1.0 + nu));
    const double em_zz_ps = 0.5 * ((1.0 - eps) * (1.0 - eps) - 1.0);
    const double em_xx_ps = -nu * em_zz_ps;
    const double s_zz_ps =
        lambda * (2.0 * em_xx_ps + em_zz_ps) + 2.0 * shear * em_zz_ps;
    const double cauchy_zz_ps =
        s_zz_ps / ((1.0 + seal) * (1.0 + seal));
    const char *materials[3] = {
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,ZERO=0.\n1.e-5\n",
        NULL, NULL
    };
    int group;

    for (group = 0; group < 3; ++group) {
        int count = (group == 0) ? 8 : 4;
        int i;

        for (i = 0; i < count; ++i) {
            const char *name_type;
            const char *mesh;
            const char *section;
            const char *boundary;
            char text[8192];
            char name[128];
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxStaticResult result;
            CcxError error;
            double scale;
            double max_disp = 0.0;
            double max_mech = 0.0;
            double max_stress = 0.0;
            int plane_strain;
            int plane_stress;
            int axisym;
            int node;
            int status;

            if (group == 0) {
                name_type = nl_2d_type_names[i];
                mesh = nl_2d_meshes[i];
                section = nl_2d_sections[i];
            } else if (group == 1) {
                name_type = nl_2d_cps_type_names[i];
                mesh = nl_2d_cps_meshes[i];
                section = "1.\n";
            } else {
                name_type = nl_2d_reduced_type_names[i];
                mesh = nl_2d_reduced_meshes[i];
                section = nl_2d_reduced_sections[i];
            }
            plane_strain = strncmp(name_type, "CPE", 3) == 0;
            plane_stress = strncmp(name_type, "CPS", 3) == 0;
            axisym = strncmp(name_type, "CAX", 3) == 0;
            if (axisym) {
                boundary = (strlen(name_type) >= 4 &&
                            name_type[3] == '6')
                               ? "1,2,2\n2,2,2\n4,2,2\n"
                               : ((strlen(name_type) >= 4 &&
                                   name_type[3] == '8')
                                      ? "1,2,2\n2,2,2\n5,2,2\n"
                                      : "1,2,2\n2,2,2\n");
            } else {
                boundary = "1,1,2\n2,2,2\n";
            }
            scale = plane_strain ? seal : eps;
            NL_REQUIRE(nl_t_build_input(text, sizeof(text), mesh, section,
                                        boundary, materials[0], 20.0, 220.0),
                       "构造二维几何非线性热膨胀输入失败");
            snprintf(name, sizeof(name), "nl_2d_thermal_%s.inp", name_type);
            status = run_nl_case(name, text, &model, &spec, &result, &error);
            if (status != CCX_OK) {
                fprintf(stderr, "type %s failed: %s\n", name_type,
                        error.message);
            }
            NL_REQUIRE(status == CCX_OK, error.message);
            for (node = 0; node < model.node_count; ++node) {
                double dx = fabs(result.displacements[node * 3] -
                                 scale * model.nodes[node].xyz[0]);
                double dy = fabs(result.displacements[node * 3 + 1] -
                                 scale * model.nodes[node].xyz[1]);
                if (dx > max_disp) {
                    max_disp = dx;
                }
                if (dy > max_disp) {
                    max_disp = dy;
                }
            }
            NL_CHECK(max_disp < 1.0e-9,
                     "二维热膨胀节点位移应满足总伸长的解析位移场");
            if (plane_stress || axisym) {
                for (node = 0; node < 6 * result.element_ip_offset[1];
                     ++node) {
                    if (fabs(result.element_stress[node]) > max_stress) {
                        max_stress = fabs(result.element_stress[node]);
                    }
                    if (fabs(result.element_mechanical_strain[node]) >
                        max_mech) {
                        max_mech = fabs(result.element_mechanical_strain[node]);
                    }
                }
                NL_CHECK(max_stress < 1.0e-8 && max_mech < 1.0e-10,
                         "平面应力和轴对称自由热膨胀应无热应力和机械应变");
                NL_CHECK(fabs(result.element_strain[0] -
                              (eps + 0.5 * eps * eps)) < 1.0e-10 &&
                             fabs(result.element_strain[2] -
                                  (eps + 0.5 * eps * eps)) < 1.0e-10,
                         "自由热膨胀总 Green-Lagrange 应变应含热伸长二阶项");
            } else {
                for (node = 0; node < 6 * result.element_ip_offset[1];
                     ++node) {
                    if (fabs(result.element_stress[node]) > max_stress) {
                        max_stress = fabs(result.element_stress[node]);
                    }
                }
                NL_CHECK(fabs(result.element_stress[0]) < 1.0e-7 &&
                             fabs(result.element_stress[1]) < 1.0e-7 &&
                             fabs(result.element_stress[2] - cauchy_zz_ps) <
                                 1.0e-7,
                         "平面应变自由热膨胀应满足面内零应力与解析 zz 应力");
                NL_CHECK(fabs(result.element_mechanical_strain[0] -
                              em_xx_ps) < 1.0e-10 &&
                             fabs(result.element_mechanical_strain[2] -
                                  em_zz_ps) < 1.0e-10,
                         "平面应变热弹性机械应变应按 F-H 约定扣除热伸长");
                NL_CHECK(fabs(result.element_stress[3]) < 1.0e-8 &&
                             fabs(result.element_stress[4]) < 1.0e-8 &&
                             fabs(result.element_stress[5]) < 1.0e-8,
                         "平面应变自由热膨胀剪应力应为零");
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    /* 完全固定平面应力与轴对称热应力解析解。 */
    {
        static const char *const mesh_cps =
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=CPS4,ELSET=E\n1,1,2,3,4\n";
        static const char *const mesh_cax =
            "*NODE,NSET=NALL\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
            "*ELEMENT,TYPE=CAX4,ELSET=E\n1,1,2,3,4\n";
        static const char *const fixed =
            "1,1,2\n2,1,2\n3,1,2\n4,1,2\n";
        double em_in = 0.5 * ((1.0 - eps) * (1.0 - eps) - 1.0);
        double em_z = -(lambda / (lambda + 2.0 * shear)) * (2.0 * em_in);
        double w_z = sqrt(1.0 + 2.0 * em_z);
        double f_z = w_z + eps;
        double sxx = (2.0 * lambda + 2.0 * shear) * em_in +
                     lambda * em_z;
        double cauchy = sxx / f_z;
        char text[8192];
        char path[1200];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;

        NL_REQUIRE(nl_t_build_input(text, sizeof(text), mesh_cps, "1.\n",
                                    fixed, materials[0], 0.0, 200.0),
                   "构造平面应力固定热应力输入失败");
        status = run_nl_case("nl_2d_thermal_cps_fixed.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.element_mechanical_strain[0] - em_in) < 1e-10 &&
                     fabs(result.element_mechanical_strain[2] - em_z) < 1e-10,
                 "固定平面应力机械应变应满足 Szz=0 缩聚解析");
        NL_CHECK(fabs(result.element_strain[2] -
                      (0.5 * (f_z * f_z - 1.0))) < 1.0e-10,
                 "固定平面应力总厚度应变应由总厚度伸长给出");
        NL_CHECK(fabs(result.element_stress[0] - cauchy) < 1e-7 &&
                     fabs(result.element_stress[2]) < 1.0e-8,
                 "固定平面应力 Cauchy 应力应满足 σzz=0 与解析 σxx");
        NL_CHECK(result.element_internal_energy[0] > 0.0,
                 "约束热应力应产生正的内能");
        snprintf(path, sizeof(path), "%s/nl_2d_thermal_cps_fixed_out",
                 g_nl_workdir);
        status = ccx_output_write_results(&model, &spec, &result, path,
                                          &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        {
            size_t used = strlen(path);
            snprintf(path + used, sizeof(path) - used, ".dat");
        }
        NL_CHECK(file_contains(path, "mechanical strains (elem, integ.pnt."),
                 "二维几何非线性热弹性 DAT 应写出 ME 机械应变块");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(nl_t_build_input(text, sizeof(text), mesh_cax, "",
                                    fixed, materials[0], 0.0, 200.0),
                   "构造轴对称固定热应力输入失败");
        status = run_nl_case("nl_2d_thermal_cax_fixed.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        {
            double em = 0.5 * ((1.0 - eps) * (1.0 - eps) - 1.0);
            double stress = (3.0 * lambda + 2.0 * shear) * em;
            int i;

            NL_CHECK(fabs(result.element_stress[0] - stress) < 1e-7 &&
                         fabs(result.element_stress[1] - stress) < 1e-7 &&
                         fabs(result.element_stress[2] - stress) < 1e-7,
                     "固定轴对称热应力应含环向与径向/轴向解析分量");
            for (i = 0; i < 3; ++i) {
                NL_CHECK(fabs(result.element_mechanical_strain[i] - em) <
                             1e-10,
                         "固定轴对称机械应变应在三方向按 F-H 约定相等");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 温度相关 E/alpha 与常值等效材料比较并验证两增量温度 ramp。 */
    {
        static const char *const variable =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
            "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n";
        static const char *const constant =
            "*MATERIAL,NAME=M\n*ELASTIC\n500.,0.3\n"
            "*EXPANSION,ZERO=0.\n2.e-5\n";
        static const char *const fixed_cpe =
            "1,1,2\n2,1,2\n3,1,2\n4,1,2\n";
        char input_v[8192];
        char input_c[8192];
        CcxModel mv;
        CcxModel mc;
        CcxAnalysisSpec sv;
        CcxAnalysisSpec sc;
        CcxStaticResult rv;
        CcxStaticResult rc;
        CcxError ev;
        CcxError ec;
        int i;
        int status;

        snprintf(input_v, sizeof(input_v),
                 "%s%s*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                 "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                 "*BOUNDARY\n%s"
                 "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1e-6,1.\n"
                 "*TEMPERATURE\nNALL,100.\n*END STEP\n",
                 nl_2d_meshes[1], variable, fixed_cpe);
        snprintf(input_c, sizeof(input_c),
                 "%s%s*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                 "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                 "*BOUNDARY\n%s"
                 "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1e-6,1.\n"
                 "*TEMPERATURE\nNALL,100.\n*END STEP\n",
                 nl_2d_meshes[1], constant, fixed_cpe);
        status = run_nl_case("nl_2d_thermal_tdep_v.inp", input_v, &mv, &sv,
                             &rv, &ev);
        NL_REQUIRE(status == CCX_OK, ev.message);
        status = run_nl_case("nl_2d_thermal_tdep_c.inp", input_c, &mc, &sc,
                             &rc, &ec);
        NL_REQUIRE(status == CCX_OK, ec.message);
        NL_CHECK(rv.history_count == 2 && rc.history_count == 2,
                 "温度 ramp 两增量分析应记录两个收敛增量");
        for (i = 0; i < 6; ++i) {
            NL_CHECK(fabs(rv.element_stress[i] - rc.element_stress[i]) <
                         1.0e-8,
                     "温度相关 E/alpha 热应力应与 T=100 常值材料一致");
            NL_CHECK(fabs(rv.element_mechanical_strain[i] -
                          rc.element_mechanical_strain[i]) < 1.0e-10,
                     "温度相关材料机械应变应与等效常值材料一致");
        }
        ccx_static_result_free(&rv);
        ccx_analysis_spec_free(&sv);
        ccx_model_free(&mv);
        ccx_static_result_free(&rc);
        ccx_analysis_spec_free(&sc);
        ccx_model_free(&mc);
    }

    /* 不支持组合与缺少膨胀定义拒绝。 */
    {
        static const char *const plastic =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
            "*PLASTIC\n10.,0.\n20.,0.1\n*EXPANSION\n1.e-5\n";
        static const char *const hyper =
            "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
            "*EXPANSION\n1.e-5\n";
        static const char *const no_expansion =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
        static const char *const plain =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n";
        const char *mats[3] = {plastic, hyper, no_expansion};
        const char *tokens[3] = {"塑性或蠕变", "超弹性", "EXPANSION"};
        char text[8192];
        int i;

        for (i = 0; i < 3; ++i) {
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxStaticResult result;
            CcxError error;
            int status;

            NL_REQUIRE(nl_t_build_input(text, sizeof(text),
                                        nl_2d_meshes[1], "1.\n",
                                        "1,1,2\n2,2,2\n4,1,1\n", mats[i],
                                        0.0, 100.0),
                       "构造二维热弹性拒绝输入失败");
            status = run_nl_case("nl_2d_thermal_reject.inp", text, &model,
                                 &spec, &result, &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, tokens[i]) != NULL,
                     "二维 NLGEOM 热弹性不支持组合应明确拒绝");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        NL_REQUIRE(nl_t_build_input(text, sizeof(text), nl_2d_meshes[1],
                                    "1.\n", "1,1,2\n2,2,2\n4,1,1\n",
                                    plain, 0.0, 0.0),
                   "构造零温差二维热弹性输入失败");
        {
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxStaticResult result;
            CcxError error;
            int status = run_nl_case("nl_2d_thermal_zero.inp", text, &model,
                                     &spec, &result, &error);

            NL_CHECK(status == CCX_OK, error.message);
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}
