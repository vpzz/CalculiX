#include "test_eigen_common.h"

/*
 * 检查阶段43：模态与屈曲步 `*NODE PRINT`/`*NODE FILE`/`*EL PRINT`/
 * `*EL FILE` 的 U/ROT 与 S/E 分量解析、FREQUENCY/NSET/ELSET 保存、
 * 空块关闭和第二分析步输出请求复位，以及未支持分量/集合/频率的错误边界。
 */
void test_eigen_output_parser(void)
{
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*NSET,NSET=N2\n2\n"
        "*ELSET,ELSET=ESET\n1\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const modal_step =
        "*STEP\n*FREQUENCY\n2\n"
        "*NODE PRINT,NSET=N2,FREQUENCY=2\nU,ROT\n"
        "*NODE FILE,OUTPUT=3D,FREQUENCY=3\nU,ROT\n"
        "*EL PRINT,ELSET=ESET,FREQUENCY=4\nS,E\n"
        "*EL FILE,FREQUENCY=5,OUTPUT=3D\nS,E,NOE\n"
        "*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n2,1.e-8\n*CLOAD\n2,1,-1.\n"
        "*NODE PRINT\nU,ROT\n"
        "*NODE FILE\nROT\n"
        "*EL PRINT\nS,E\n"
        "*EL FILE\nS,E,NOE\n"
        "*END STEP\n";
    static const char *const zero_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,FREQUENCY=0\n"
        "*EL PRINT,FREQUENCY=0\n"
        "*END STEP\n";
    static const char *const preload_reset =
        "*STEP\n*STATIC\n*NODE PRINT\nU,ROT\n*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const error_blocks[10] = {
        "*NODE PRINT\nFOO\n",
        "*EL PRINT\nSDV\n",
        "*NODE FILE\nFOO\n",
        "*EL FILE\nSDV\n",
        "*EL FILE\nENER\n",
        "*NODE PRINT\nV\n",
        "*NODE PRINT,FREQUENCY=-1\nU\n",
        "*NODE PRINT,NSET=NOPE\nU\n",
        "*EL PRINT,ELSET=NOPE\nS\n",
        "*NODE PRINT\nU\n*NODE PRINT\nROT\n"
    };
    static const char *const error_messages[10] = {
        "不支持", "不支持", "不支持", "不支持", "DYNAMIC", "DYNAMIC",
        "FREQUENCY", "节点集合", "单元集合", "重复"
    };
    char text[4096];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    int status;
    int i;

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           modal_step) < (int)sizeof(text),
                  "构造模态输出解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case("eigen_output_parser_modal.inp", text, &model,
                              &spec, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.node_print_u == 1 && spec.node_print_rot == 1 &&
                    spec.node_print_nt == 0 && spec.node_print_rf == 0,
                "模态步 *NODE PRINT 应保存 U/ROT 请求");
    EIGEN_CHECK(spec.node_print_frequency == 2.0 &&
                    strcmp(spec.node_print_nset, "N2") == 0,
                "模态步 *NODE PRINT 应保存 NSET 与 FREQUENCY");
    EIGEN_CHECK(spec.node_file_u == 1 && spec.node_file_rot == 1 &&
                    spec.node_file_frequency == 3,
                "模态步 *NODE FILE 应保存 U/ROT 与 FREQUENCY");
    EIGEN_CHECK(spec.el_print_s == 1 && spec.el_print_e == 1 &&
                    spec.el_print_frequency == 4.0 &&
                    spec.el_print_peeq == 0 && spec.el_print_cent == 0,
                "模态步 *EL PRINT 应保存 S/E 与 FREQUENCY");
    EIGEN_CHECK(strcmp(spec.el_print_elset, "ESET") == 0,
                "模态步 *EL PRINT 应保存 ELSET");
    EIGEN_CHECK(spec.el_file_s == 1 && spec.el_file_e == 1 &&
                    spec.el_file_noe == 1 && spec.el_file_frequency == 5 &&
                    spec.el_file_peeq == 0,
                "模态步 *EL FILE 应保存 S/E/NOE 与 FREQUENCY");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           buckle_step) < (int)sizeof(text),
                  "构造屈曲输出解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case("eigen_output_parser_buckle.inp", text, &model,
                              &spec, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.has_buckle == 1 && spec.eigen_count == 2,
                "屈曲步应保存 *BUCKLE 模态数");
    EIGEN_CHECK(spec.node_print_u == 1 && spec.node_print_rot == 1 &&
                    spec.node_file_rot == 1 && spec.node_file_u == 0,
                "屈曲步应保存节点 U/ROT 输出请求");
    EIGEN_CHECK(spec.el_print_s == 1 && spec.el_print_e == 1 &&
                    spec.el_file_s == 1 && spec.el_file_e == 1 &&
                    spec.el_file_noe == 1,
                "屈曲步应保存单元 S/E 输出请求");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           zero_step) < (int)sizeof(text),
                  "构造 FREQUENCY=0 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case("eigen_output_parser_zero.inp", text, &model,
                              &spec, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.node_print_u == 0 && spec.node_print_rot == 0 &&
                    spec.el_print_s == 0 && spec.el_print_e == 0 &&
                    spec.node_file_u == 0 && spec.el_file_s == 0,
                "FREQUENCY=0 空块应允许并关闭输出分量");
    EIGEN_CHECK(spec.node_print_frequency == 0.0 &&
                    spec.el_print_frequency == 0.0 &&
                    spec.node_file_frequency == 1 &&
                    spec.el_file_frequency == 1,
                "FREQUENCY=0 应保存零打印频率并保持文件输出默认频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           preload_reset) < (int)sizeof(text),
                  "构造预载后频率步复位输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case("eigen_output_parser_reset.inp", text, &model,
                              &spec, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.has_frequency == 1 && spec.has_static == 0,
                "第二分析步应切换为频率分析");
    EIGEN_CHECK(spec.node_print_u == 0 && spec.node_print_rot == 0 &&
                    spec.node_file_u == 0 && spec.node_file_rot == 0 &&
                    spec.el_print_s == 0 && spec.el_print_e == 0 &&
                    spec.el_file_s == 0 && spec.el_file_e == 0,
                "第二分析步开始应复位全部输出分量请求");
    EIGEN_CHECK(spec.node_print_frequency == 1.0 &&
                    spec.el_print_frequency == 1.0 &&
                    spec.node_file_frequency == 1 &&
                    spec.el_file_frequency == 1 &&
                    spec.node_print_nset[0] == '\0' &&
                    spec.el_print_elset[0] == '\0',
                "第二分析步开始应复位输出频率与集合过滤");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < (int)(sizeof(error_blocks) / sizeof(error_blocks[0]));
         ++i) {
        EIGEN_CHECK(snprintf(text, sizeof(text), "%s*STEP\n*FREQUENCY\n1\n%s"
                             "*END STEP\n",
                             truss_base, error_blocks[i]) <
                        (int)sizeof(text),
                    "构造模态输出错误输入失败");
        snprintf(name, sizeof(name), "eigen_output_parser_err_%d.inp", i);
        EIGEN_CHECK(eigen_expect_error(name, text, error_messages[i]),
                    "模态输出未支持分量/选项/集合/频率应明确报错");
    }
}

/*
 * 检查阶段43：模态与屈曲振型的 U/ROT/S/E 数值输出。覆盖单自由度桁架解析
 * 应力/应变、多模态输出数量与 FREQUENCY 过滤、NSET/ELSET 过滤、屈曲模态
 * U/S/E、S/E 与同一振型向量作静力位移时的线性单元结果一致性，以及
 * FREQUENCY=0 关闭逐模态输出。
 */
void test_eigen_output_numerical(void)
{
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*NSET,NSET=N2\n2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const truss_full_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=N2\nU,ROT\n"
        "*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n"
        "*EL FILE\nS,E\n"
        "*END STEP\n";
    static const char *const beam_filter_step =
        "*STEP\n*FREQUENCY\n4\n"
        "*NODE PRINT,FREQUENCY=2\nU\n"
        "*EL PRINT,FREQUENCY=3\nS\n"
        "*END STEP\n";
    static const char *const chain_base =
        "*NODE\n1,0,0,0\n2,1.2,0,0\n3,2.7,0,0\n4,3.5,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n3,3,4\n"
        "*ELSET,ELSET=E1\n1\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n4,2,3\n"
        "*STEP\n*FREQUENCY\n2\n"
        "*EL PRINT,ELSET=E1\nS\n"
        "*NODE PRINT\nU\n"
        "*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n9, 1, -0.05\n"
        "*NODE PRINT\nU,ROT\n*NODE FILE\nU\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n"
        "*END STEP\n";
    static const char *const zero_print_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,FREQUENCY=0\nU\n"
        "*EL PRINT,FREQUENCY=0\nS\n"
        "*NODE FILE,FREQUENCY=0\nU\n"
        "*EL FILE,FREQUENCY=0\nS\n"
        "*END STEP\n";
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    CcxStaticResult reference;
    char *dat;
    char *frd;
    int status;

    /* 单自由度桁架模态：U、ROT、积分点 S/E 与节点平均结果。 */
    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           truss_full_step) < (int)sizeof(text),
                  "构造桁架模态输出输入失败");
    status = run_eigen_case("eigen_output_truss.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "桁架模态数量错误");
    EIGEN_REQUIRE(result.mode_results != NULL,
                  "请求 S/E 输出后应计算模态单元结果");
    {
        double displacement = result.mode_shapes[1 * 6];
        double strain = 0.5 * displacement;
        double stress = 1000.0 * strain;
        ccx_int node_id;
        ccx_int element_id;
        ccx_int point;
        ccx_int modes[4];
        double values[3];
        double comps[6];
        size_t total_ip;
        size_t k;
        int identical = 1;

        EIGEN_REQUIRE(result.mode_results[0].element_ip_count[0] == 1,
                      "桁架单元应有 1 个积分点结果");
        EIGEN_CHECK(eigen_close(result.mode_results[0].element_strain[0],
                                strain, 1.0e-12) &&
                        eigen_close(result.mode_results[0].element_stress[0],
                                    stress, 1.0e-12),
                    "模态积分点应变/应力应等于振型轴向应变与 E*应变");
        EIGEN_CHECK(eigen_close(result.mode_results[0].nodal_stress[0],
                                stress, 1.0e-12) &&
                        eigen_close(result.mode_results[0].nodal_stress[6],
                                    stress, 1.0e-12),
                    "模态节点平均应力应等于单元轴向应力");
        EIGEN_CHECK(eigen_close(result.mode_results[0].element_axial_stress[0],
                                stress, 1.0e-12) &&
                        eigen_close(result.mode_results[0].element_axial_force[0],
                                    stress, 1.0e-12),
                    "模态桁架轴向应力与轴力应等于 E*应变与应力*面积");

        ccx_static_result_init(&reference);
        status = ccx_analysis_evaluate_linear_results(
            &model, &spec, result.mode_shapes, &reference, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        total_ip = (size_t)reference.element_ip_offset[model.element_count];
        for (k = 0; k < total_ip * 6; ++k) {
            if (!eigen_close(reference.element_stress[k],
                             result.mode_results[0].element_stress[k],
                             1.0e-14) ||
                !eigen_close(reference.element_strain[k],
                             result.mode_results[0].element_strain[k],
                             1.0e-14)) {
                identical = 0;
            }
        }
        for (k = 0; k < (size_t)model.node_count * 6; ++k) {
            if (!eigen_close(reference.nodal_stress[k],
                             result.mode_results[0].nodal_stress[k],
                             1.0e-14) ||
                !eigen_close(reference.nodal_strain[k],
                             result.mode_results[0].nodal_strain[k],
                             1.0e-14)) {
                identical = 0;
            }
        }
        ccx_static_result_free(&reference);
        EIGEN_CHECK(identical,
                    "模态 S/E 应与同一振型向量作静力位移时完全一致");

        snprintf(base, sizeof(base), "%s/eigen_output_truss", g_eigen_workdir);
        status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                                &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        dat = eigen_read_text(dat_path);
        EIGEN_REQUIRE(dat != NULL, "模态输出 .dat 读取失败");
        frd = eigen_read_text(frd_path);
        EIGEN_REQUIRE(frd != NULL, "模态输出 .frd 读取失败");

        EIGEN_CHECK(strstr(dat, "E I G E N V A L U E   O U T P U T") != NULL &&
                        strstr(dat, "      1   7.5000000E+02") != NULL,
                    "既有特征值输出表格式与第一阶特征值应保持不变");
        EIGEN_CHECK(eigen_count_text(
                        dat,
                        "displacements (vx,vy,vz) for set N2 and mode 1, "
                        "eigenvalue") == 1,
                    "DAT 位移块标题应含 NSET、模态号与特征值");
        EIGEN_CHECK(eigen_dat_node_row(
                        dat,
                        "displacements (vx,vy,vz) for set N2 and mode 1",
                        0, &node_id, values) &&
                        node_id == 2 &&
                        eigen_close(values[0], displacement, 1.0e-5) &&
                        fabs(values[1]) < 1.0e-6 &&
                        fabs(values[2]) < 1.0e-6,
                    "DAT 位移块数值应等于振型平移分量并仅输出 NSET 节点");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "displacements (vx,vy,vz) for set N2 and mode 1") ==
                        1,
                    "DAT 位移块应按 NSET 仅输出 1 个节点");
        EIGEN_CHECK(eigen_dat_node_row(
                        dat,
                        "rotations (rotx,roty,rotz) for set N2 and mode 1",
                        0, &node_id, values) &&
                        node_id == 2 && fabs(values[0]) < 1.0e-6 &&
                        fabs(values[1]) < 1.0e-6 &&
                        fabs(values[2]) < 1.0e-6,
                    "桁架振型 DAT 转角块应为零");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) "
                        "for set ALL and mode 1") == 1,
                    "桁架应变块应仅有 1 行积分点结果");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) "
                        "for set ALL and mode 1",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0], strain, 1.0e-5) &&
                        fabs(comps[1]) < 1.0e-6,
                    "DAT 应变块 exx 应等于振型轴向应变");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set ALL and mode 1",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0], stress, 1.0e-5) &&
                        fabs(comps[1]) < 1.0e-6,
                    "DAT 应力块 sxx 应等于 E*轴向应变");
        EIGEN_CHECK(eigen_count_text(frd, " -4  DISP        4    1") == 1 &&
                        eigen_count_text(frd, " -4  ROT         4    1") == 1 &&
                        eigen_count_text(frd, " -4  STRESS      6    1") == 1 &&
                        eigen_count_text(frd, " -4  TOSTRAIN    6    1") == 1,
                    "FRD 应含按请求的 DISP/ROT/STRESS/TOSTRAIN 各 1 个块");
        EIGEN_CHECK(eigen_count_text(frd, "MODAL") == 1 &&
                        eigen_frd_mode_numbers(frd, modes, 4) == 1 &&
                        modes[0] == 1,
                    "FRD 模态步长头应含 MODAL 标识与模态 1");
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  DISP        4    1", 1,
                                       &node_id, values, 3) &&
                        node_id == 2 &&
                        eigen_close(values[0], displacement, 1.0e-4),
                    "FRD 位移振型数值应与既有模态输出一致");
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  ROT         4    1", 1,
                                       &node_id, values, 3) &&
                        node_id == 2 && fabs(values[0]) < 1.0e-6,
                    "FRD 转角振型块对桁架应为零");
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  STRESS      6    1", 0,
                                       &node_id, comps, 6) &&
                        node_id == 1 &&
                        eigen_close(comps[0], stress, 1.0e-4) &&
                        fabs(comps[1]) < 1.0e-6,
                    "FRD 应力块应输出节点平均应力");
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  TOSTRAIN    6    1", 1,
                                       &node_id, comps, 6) &&
                        node_id == 2 &&
                        eigen_close(comps[0], strain, 1.0e-4),
                    "FRD 应变块应输出节点平均总应变");
        free(dat);
        free(frd);
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 四阶悬臂梁模态：NODE PRINT/EL PRINT 的 FREQUENCY 过滤与模态块数量。 */
    status = run_beam_case("eigen_output_beam_filter.inp", beam_filter_step,
                           &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 4 && result.mode_results != NULL,
                  "悬臂梁模态结果或单元结果缺失");
    {
        ccx_int node_id;
        ccx_int element_id;
        ccx_int point;
        double values[3];
        double comps[6];

        snprintf(base, sizeof(base), "%s/eigen_output_beam_filter",
                 g_eigen_workdir);
        status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                                &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        dat = eigen_read_text(dat_path);
        EIGEN_REQUIRE(dat != NULL, "梁模态输出 .dat 读取失败");
        frd = eigen_read_text(frd_path);
        EIGEN_REQUIRE(frd != NULL, "梁模态输出 .frd 读取失败");

        EIGEN_CHECK(eigen_count_text(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode ") ==
                        2,
                    "NODE PRINT,FREQUENCY=2 应输出第 1、3 阶模态位移块");
        EIGEN_CHECK(eigen_count_text(dat, "stresses (elem") == 2,
                    "EL PRINT,FREQUENCY=3 应输出第 1、4 阶模态应力块");
        EIGEN_CHECK(strstr(dat, "and mode 1, eigenvalue") != NULL &&
                        strstr(dat, "and mode 3, eigenvalue") != NULL &&
                        strstr(dat, "and mode 4, eigenvalue") != NULL &&
                        strstr(dat, "and mode 2, eigenvalue") == NULL,
                    "模态块标题应按输出频率仅标识被选中的模态");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode 1, "
                        "eigenvalue") == 9,
                    "梁模态位移块应输出全部 9 个节点");
        EIGEN_CHECK(eigen_dat_node_row(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode 1, "
                        "eigenvalue",
                        8, &node_id, values) &&
                        node_id == 9 &&
                        eigen_close(values[0], result.mode_shapes[8 * 6],
                                    1.0e-5),
                    "梁模态位移块应输出节点 9 的振型平移分量");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set ALL and mode 1, eigenvalue",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0],
                                    result.mode_results[0].element_stress[0],
                                    1.0e-5),
                    "梁模态应力块应写出来自振型的单元应力");
        EIGEN_CHECK(strstr(frd, "1PMODE") == NULL,
                    "未请求 *NODE FILE/*EL FILE 时 FRD 不应写模态结果头");
        free(dat);
        free(frd);
        (void)status;
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两单元桁架链：EL PRINT,ELSET 过滤仅输出指定单元。 */
    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s", chain_base) <
                      (int)sizeof(text),
                  "构造多单元桁架输出输入失败");
    status = run_eigen_case("eigen_output_chain.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2 && result.mode_results != NULL,
                  "多单元桁架模态数量错误");
    {
        ccx_int element_id;
        ccx_int point;
        double comps[6];

        snprintf(base, sizeof(base), "%s/eigen_output_chain", g_eigen_workdir);
        status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                                &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        dat = eigen_read_text(dat_path);
        EIGEN_REQUIRE(dat != NULL, "桁架链模态输出 .dat 读取失败");
        EIGEN_CHECK(eigen_count_text(dat, "stresses (elem") == 2,
                    "两阶模态应各输出 1 个应力块");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set E1 and mode 1, eigenvalue") == 1,
                    "EL PRINT,ELSET=E1 应仅输出集合内单元 1 的积分点");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set E1 and mode 1, eigenvalue",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1,
                    "ELSEL 过滤后的应力块应只包含单元 1");
        EIGEN_CHECK(eigen_count_text(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode ") ==
                        2,
                    "两阶模态应各输出 1 个位移块");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode 2, "
                        "eigenvalue") == 4,
                    "未设置 NSET 时位移块应输出全部 4 个节点");
        free(dat);
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 悬臂屈曲模态：U/S/E 输出与屈曲因子块标题。 */
    status = run_beam_case("eigen_output_buckle.inp", buckle_step, &model,
                           &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.is_buckling && result.mode_count == 1 &&
                      result.mode_results != NULL,
                  "屈曲模态结果或单元结果缺失");
    {
        ccx_int node_id;
        ccx_int modes[4];
        double values[3];
        size_t k;
        int identical = 1;

        ccx_static_result_init(&reference);
        status = ccx_analysis_evaluate_linear_results(
            &model, &spec, result.mode_shapes, &reference, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        for (k = 0; k < (size_t)reference.element_ip_offset[model.element_count]
                                * 6;
             ++k) {
            if (!eigen_close(reference.element_stress[k],
                             result.mode_results[0].element_stress[k],
                             1.0e-14) ||
                !eigen_close(reference.element_strain[k],
                             result.mode_results[0].element_strain[k],
                             1.0e-14)) {
                identical = 0;
            }
        }
        ccx_static_result_free(&reference);
        EIGEN_CHECK(identical,
                    "屈曲模态 S/E 应与同一振型向量作静力位移时一致");

        snprintf(base, sizeof(base), "%s/eigen_output_buckle", g_eigen_workdir);
        status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                                &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        dat = eigen_read_text(dat_path);
        EIGEN_REQUIRE(dat != NULL, "屈曲模态输出 .dat 读取失败");
        frd = eigen_read_text(frd_path);
        EIGEN_REQUIRE(frd != NULL, "屈曲模态输出 .frd 读取失败");
        EIGEN_CHECK(strstr(dat,
                           "B U C K L I N G   F A C T O R   O U T P U T") !=
                        NULL,
                    "既有屈曲因子输出表应保持不变");
        EIGEN_CHECK(strstr(dat, "BUCKLING FACTOR") != NULL &&
                        strstr(dat, "and mode 1, buckling factor") != NULL,
                    "屈曲模态块标题应含屈曲因子");
        EIGEN_CHECK(eigen_dat_node_row(
                        dat, "displacements (vx,vy,vz) for set ALL and mode 1",
                        8, &node_id, values) &&
                        node_id == 9 &&
                        eigen_close(values[0], result.mode_shapes[8 * 6],
                                    1.0e-5),
                    "屈曲模态位移块应输出振型平移分量");
        EIGEN_CHECK(eigen_count_text(dat, "stresses (elem") == 1 &&
                        eigen_count_text(dat, "strains (elem") == 1,
                    "屈曲模态应各输出 1 个应力/应变块");
        EIGEN_CHECK(eigen_count_text(frd, "MODAL") == 1 &&
                        eigen_frd_mode_numbers(frd, modes, 4) == 1 &&
                        modes[0] == 1,
                    "屈曲模态 FRD 头应标注 MODAL 与模态 1");
        EIGEN_CHECK(eigen_count_text(frd, " -4  DISP        4    1") == 1 &&
                        eigen_count_text(frd, " -4  STRESS      6    1") == 1 &&
                        eigen_count_text(frd, " -4  TOSTRAIN    6    1") == 1 &&
                        eigen_count_text(frd, " -4  ROT         4    1") == 0,
                    "屈曲 FRD 应含 DISP/STRESS/TOSTRAIN 且未请求 ROT 时不写 ROT");
        free(dat);
        free(frd);
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* FREQUENCY=0 的非空打印块按约定关闭逐模态输出，且不计算 S/E 数组。 */
    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           zero_print_step) < (int)sizeof(text),
                  "构造 FREQUENCY=0 模态输出输入失败");
    status = run_eigen_case("eigen_output_zero_print.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.node_print_u == 1 && spec.el_print_s == 1 &&
                    spec.node_file_u == 1 && spec.el_file_s == 1 &&
                    spec.node_print_frequency == 0.0 &&
                    spec.el_print_frequency == 0.0 &&
                    spec.node_file_frequency == 0 &&
                    spec.el_file_frequency == 0,
                "FREQUENCY=0 应保存分量请求与零输出频率");
    EIGEN_CHECK(result.mode_results == NULL,
                "输出频率为零时不应计算模态单元结果数组");
    snprintf(base, sizeof(base), "%s/eigen_output_zero_print",
             g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "FREQUENCY=0 模态输出 .dat 读取失败");
    EIGEN_CHECK(strstr(dat, "E I G E N V A L U E   O U T P U T") != NULL &&
                    strstr(dat, "displacements (vx,vy,vz)") == NULL &&
                    strstr(dat, "stresses (elem") == NULL,
                "FREQUENCY=0 时应保留特征值表但不写 U/S 模态块");
    free(dat);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    frd = eigen_read_text(frd_path);
    EIGEN_REQUIRE(frd != NULL, "FREQUENCY=0 模态输出 .frd 读取失败");
    EIGEN_CHECK(strstr(frd, "1PMODE") == NULL &&
                    strstr(frd, " -4  DISP") == NULL,
                "FREQUENCY=0 时 FRD 不应写模态步头与振型块");
    free(frd);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查阶段43：多模态 .dat/.frd 的模态块顺序、数量与数值。悬臂梁两阶模态
 * 同时请求 U/ROT/S/E，检查每模态标题和 U、ROT、E、S 块顺序，FRD 每模态
 * DISP、ROT、STRESS、TOSTRAIN 顺序与第二阶振型数值。
 */
void test_eigen_output_blocks(void)
{
    static const char *const block_step =
        "*STEP\n*FREQUENCY\n2\n"
        "*NODE PRINT\nU,ROT\n"
        "*EL PRINT\nS,E\n"
        "*NODE FILE\nU,ROT\n"
        "*EL FILE\nS,E\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char *dat;
    char *frd;
    const char *p_u;
    const char *p_r;
    const char *p_e;
    const char *p_s;
    const char *p_u2;
    int status;

    status = run_beam_case("eigen_output_blocks.inp", block_step, &model,
                           &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2 && result.mode_results != NULL,
                  "两阶悬臂梁模态或单元结果缺失");
    snprintf(base, sizeof(base), "%s/eigen_output_blocks", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "模态块测试 .dat 读取失败");
    frd = eigen_read_text(frd_path);
    EIGEN_REQUIRE(frd != NULL, "模态块测试 .frd 读取失败");

    EIGEN_CHECK(eigen_count_text(dat, "M O D E") == 2,
                "DAT 应每个模态输出 1 个模态标题");
    p_u = strstr(dat, "displacements (vx,vy,vz) for set ALL and mode 1, "
                      "eigenvalue");
    p_r = strstr(dat, "rotations (rotx,roty,rotz) for set ALL and mode 1, "
                      "eigenvalue");
    p_e = strstr(dat, "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) "
                      "for set ALL and mode 1, eigenvalue");
    p_s = strstr(dat, "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                      "for set ALL and mode 1, eigenvalue");
    p_u2 = strstr(dat, "displacements (vx,vy,vz) for set ALL and mode 2, "
                       "eigenvalue");
    EIGEN_CHECK(p_u != NULL && p_r != NULL && p_e != NULL && p_s != NULL &&
                    p_u2 != NULL && p_u < p_r && p_r < p_e && p_e < p_s &&
                    p_s < p_u2,
                "DAT 模态 1 块顺序应为 U、ROT、E、S 且随后为模态 2");
    EIGEN_CHECK(eigen_dat_block_rows(
                    dat, "displacements (vx,vy,vz) for set ALL and mode 1, "
                         "eigenvalue") == 9 &&
                    eigen_dat_block_rows(
                        dat, "rotations (rotx,roty,rotz) for set ALL and "
                             "mode 1, eigenvalue") == 9 &&
                    eigen_dat_block_rows(
                        dat, "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,"
                             "eyz) for set ALL and mode 1, eigenvalue") == 8 &&
                    eigen_dat_block_rows(
                        dat, "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,"
                             "syz) for set ALL and mode 1, eigenvalue") == 8,
                "DAT 位移/转角块应含 9 个节点，应变/应力块应含 8 个单元积分点");
    {
        ccx_int node_id;
        ccx_int element_id;
        ccx_int point;
        double values[3];
        double comps[6];
        size_t global_dof_count = (size_t)model.node_count * 6;

        EIGEN_CHECK(eigen_dat_node_row(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode 2, "
                        "eigenvalue",
                        1, &node_id, values) &&
                        node_id == 2 &&
                        eigen_close(
                            values[0],
                            result.mode_shapes[global_dof_count + 1 * 6],
                            1.0e-5) &&
                        eigen_close(
                            values[1],
                            result.mode_shapes[global_dof_count + 1 * 6 + 1],
                            1.0e-5),
                    "DAT 模态 2 位移块应等于第二阶振型");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) "
                        "for set ALL and mode 1, eigenvalue",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0],
                                    result.mode_results[0].element_strain[0],
                                    1.0e-5),
                    "DAT 应变块应等于振型对应的单元应变");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set ALL and mode 1, eigenvalue",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0],
                                    result.mode_results[0].element_stress[0],
                                    1.0e-5),
                    "DAT 应力块应等于振型对应的单元应力");
        EIGEN_CHECK(eigen_count_text(frd, " -4  DISP        4    1") == 2 &&
                        eigen_count_text(frd, " -4  ROT         4    1") == 2 &&
                        eigen_count_text(frd, " -4  STRESS      6    1") == 2 &&
                        eigen_count_text(frd, " -4  TOSTRAIN    6    1") == 2,
                    "FRD 应每个模态各写出 DISP/ROT/STRESS/TOSTRAIN");
        EIGEN_CHECK(eigen_count_text(frd, "MODAL") == 2 &&
                        eigen_frd_mode_numbers(frd, (ccx_int[4]){0, 0, 0, 0},
                                               4) == 2,
                    "FRD 应有两个模态步长头");
        {
            ccx_int modes[4] = {0, 0, 0, 0};

            eigen_frd_mode_numbers(frd, modes, 4);
            EIGEN_CHECK(modes[0] == 1 && modes[1] == 2,
                        "FRD 1PMODE 应依次标识模态 1 和模态 2");
        }
        {
            const char *first_disp = strstr(frd, " -4  DISP        4    1");
            const char *first_rot = strstr(frd, " -4  ROT         4    1");
            const char *first_stress = strstr(frd, " -4  STRESS      6    1");
            const char *first_strain = strstr(frd, " -4  TOSTRAIN    6    1");
            const char *second_disp;

            second_disp = (first_disp != NULL)
                              ? strstr(first_disp + 1, " -4  DISP        4    1")
                              : NULL;
            EIGEN_CHECK(first_disp != NULL && first_rot != NULL &&
                            first_stress != NULL && first_strain != NULL &&
                            second_disp != NULL && first_disp < first_rot &&
                            first_rot < first_stress &&
                            first_stress < first_strain &&
                            first_strain < second_disp,
                        "FRD 模态 1 块顺序应为 DISP、ROT、STRESS、TOSTRAIN 且随后为模态 2");
        }
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  DISP        4    1", 1,
                                       &node_id, values, 3) &&
                        node_id == 2,
                    "FRD 第一阶模态位移块应含节点 2");
        /* 第二阶模态的 DISP 块为文件中第二个 DISP 标题之后的数据。 */
        {
            const char *first_disp = strstr(frd, " -4  DISP        4    1");
            const char *second_disp =
                (first_disp != NULL)
                    ? strstr(first_disp + 1, " -4  DISP        4    1")
                    : NULL;
            const char *cursor;
            int found = 0;

            if (second_disp != NULL) {
                cursor = strchr(second_disp, '\n');
                while (cursor != NULL && *cursor != '\0') {
                    if (cursor[0] == ' ' && cursor[1] == '-' &&
                        cursor[2] == '1') {
                        double row[3];
                        ccx_int row_node = 0;
                        int consumed = 0;

                        if (sscanf(cursor, " -1%" SCNd64 "%n", &row_node,
                                   &consumed) == 1 && row_node == 9) {
                            const char *number = cursor + consumed;
                            int k;

                            for (k = 0; k < 3; ++k) {
                                char *end = NULL;
                                row[k] = strtod(number, &end);
                                number = end;
                            }
                            found = eigen_close(
                                row[0],
                                result.mode_shapes[global_dof_count + 8 * 6],
                                1.0e-4);
                            break;
                        }
                    }
                    if (cursor[0] == ' ' && cursor[1] == '-' &&
                        cursor[2] == '3') {
                        break;
                    }
                    cursor = strchr(cursor, '\n');
                    if (cursor != NULL) {
                        ++cursor;
                    }
                }
            }
            EIGEN_CHECK(found,
                        "FRD 第二阶模态位移块数值应等于第二阶振型");
        }
    }
    free(dat);
    free(frd);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

