#include "test_contact_common.h"

/*
 * 测试 *CONTACT PRINT 与 *CONTACT FILE 的选项、分量解析及错误边界。
 */
void test_contact_output_parser(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,FREQUENCY=2,SLAVE=SSLAV,"
                        "MASTER=SMAST\nCDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
                        "*CONTACT FILE,FREQUENCY=3,OUTPUT=3D,NSET=NSLAV\n"
                        "CDISP,CSTRESS\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触输出解析输入失败");
    status = parse_contact_case("ct_output_parse.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(spec.contact_print_cdis == 1 &&
                 spec.contact_print_cstr == 1 &&
                 spec.contact_print_cels == 1 &&
                 spec.contact_print_cnum == 1 &&
                 spec.contact_print_cf == 1 &&
                 spec.contact_print_cfn == 1 &&
                 spec.contact_print_cfs == 1 &&
                 fabs(spec.contact_print_frequency - 2.0) < 1.0e-12 &&
                 strcmp(spec.contact_print_slave, "SSLAV") == 0 &&
                 strcmp(spec.contact_print_master, "SMAST") == 0,
             "*CONTACT PRINT 分量、频率和面过滤选项应正确保存");
    CT_CHECK(spec.contact_file_cdisp == 1 &&
                 spec.contact_file_cstress == 1 &&
                 fabs(spec.contact_file_frequency - 3.0) < 1.0e-12 &&
                 strcmp(spec.contact_file_nset, "NSLAV") == 0,
             "*CONTACT FILE 分量、频率和 NSET 过滤选项应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n"
                        "*CONTACT PRINT\nCDISP,CSTRESS\n"
                        "*CONTACT FILE\nCDIS,CSTR\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触输出别名输入失败");
    status = parse_contact_case("ct_output_alias.inp", text, &model, &spec,
                                &error);
    CT_CHECK(status == CCX_OK &&
                 spec.contact_print_cdis == 1 &&
                 spec.contact_print_cstr == 1 &&
                 spec.contact_file_cdisp == 1 &&
                 spec.contact_file_cstress == 1,
             "CDIS/CSTR 与 CDISP/CSTRESS 别名应等价解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n"
                        "*CONTACT PRINT,FREQUENCY=0\n"
                        "*CONTACT FILE,FREQUENCY=0\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触输出零频率输入失败");
    status = parse_contact_case("ct_output_zero_freq.inp", text, &model,
                                &spec, &error);
    CT_CHECK(status == CCX_OK &&
                 spec.contact_print_frequency == 0.0 &&
                 spec.contact_file_frequency == 0.0 &&
                 spec.contact_print_cdis == 0 &&
                 spec.contact_file_cdisp == 0,
             "FREQUENCY=0 时接触输出块应允许省略分量行并关闭输出");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    {
        const char *surfaces =
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*SURFACE,NAME=SMAST\n1,S2\n";
        CT_REQUIRE(snprintf(text, sizeof(text),
                            "%s%s%s%s%s"
                            "*STEP\n*STATIC\n"
                            "*CONTACT PRINT,SLAVE=SSLAV,MASTER=SMAST,"
                            "FREQUENCY=2\n"
                            "CDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
                            "*CONTACT FILE,NSET=NSLAV,FREQUENCY=3\n"
                            "CDISP,CSTRESS\n*END STEP\n"
                            "*STEP\n*FREQUENCY\n1\n*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                            CT_PROPERTIES, surfaces) < (int)sizeof(text),
                   "构造接触输出步复位输入失败");
    }
    status = parse_contact_case("ct_output_step_reset.inp", text, &model,
                                &spec, &error);
    CT_CHECK(status == CCX_OK &&
                 spec.contact_print_cdis == 0 &&
                 spec.contact_print_cstr == 0 &&
                 spec.contact_print_cels == 0 &&
                 spec.contact_print_cnum == 0 &&
                 spec.contact_print_cf == 0 &&
                 spec.contact_print_cfn == 0 &&
                 spec.contact_print_cfs == 0 &&
                 spec.contact_file_cdisp == 0 &&
                 spec.contact_file_cstress == 0 &&
                 fabs(spec.contact_print_frequency - 1.0) < 1.0e-12 &&
                 fabs(spec.contact_file_frequency - 1.0) < 1.0e-12 &&
                 spec.contact_print_slave[0] == '\0' &&
                 spec.contact_print_master[0] == '\0' &&
                 spec.contact_file_nset[0] == '\0',
             "第二分析步开始时应复位接触输出分量、频率和过滤条件");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_contact_output_error(
        "ct_err_print_label.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT\nBOGUS\n*END STEP\n", "BOGUS",
        "*CONTACT PRINT 的未知分量应报错");
    expect_contact_output_error(
        "ct_err_print_cels_file.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\nCELS\n*END STEP\n", "CELS",
        "*CONTACT FILE 的 CELS 仍应明确报未实现");
    {
        CcxModel alias_model;
        CcxAnalysisSpec alias_spec;
        CcxError alias_error;
        char alias_text[16384];

        ccx_model_init(&alias_model);
        ccx_analysis_spec_init(&alias_spec);
        ccx_error_init(&alias_error);
        CT_REQUIRE(snprintf(alias_text, sizeof(alias_text),
                            "%s%s%s%s%s"
                            "*STEP\n*STATIC\n*CONTACT PRINT\n"
                            "CELST\n*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS,
                            CT_BOUNDARY_STACK, CT_PROPERTIES,
                            CT_CONTACT_NORMAL) < (int)sizeof(alias_text),
                   "构造 CELST 别名输入失败");
        status = parse_contact_case("ct_output_celst_alias.inp",
                                    alias_text, &alias_model, &alias_spec,
                                    &alias_error);
        CT_CHECK(status == CCX_OK &&
                     alias_spec.contact_print_cels == 1 &&
                     alias_spec.contact_print_cdis == 0,
                 "CELST 应作为 CELS 别名解析");
        ccx_analysis_spec_free(&alias_spec);
        ccx_model_free(&alias_model);
    }
    expect_contact_output_error(
        "ct_err_print_option.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT,TOTALS=YES\nCDIS\n*END STEP\n",
        "不支持选项", "*CONTACT PRINT 的未知选项应报错");
    expect_contact_output_error(
        "ct_err_print_slave.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT,SLAVE=NOPE\nCDIS\n*END STEP\n",
        "不存在的从面", "*CONTACT PRINT 的未知从面应报错");
    expect_contact_output_error(
        "ct_err_print_master.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT,MASTER=NOPE\nCDIS\n*END STEP\n",
        "不存在的主面", "*CONTACT PRINT 的未知主面应报错");
    expect_contact_output_error(
        "ct_err_print_empty.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT\n*END STEP\n", "缺少输出分量行",
        "*CONTACT PRINT 缺少分量行应报错");
    expect_contact_output_error(
        "ct_err_print_dup.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT\nCDIS\n"
        "*CONTACT PRINT\nCSTR\n*END STEP\n", "重复定义",
        "*CONTACT PRINT 重复定义应报错");
    expect_contact_output_error(
        "ct_err_file_label.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\nFOO\n*END STEP\n", "不支持输出项",
        "*CONTACT FILE 的未知分量应报错");
    expect_contact_output_error(
        "ct_err_file_cels.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\nCELS\n*END STEP\n", "CELS",
        "*CONTACT FILE 的 CELS 应明确报未实现");
    expect_contact_output_error(
        "ct_err_file_option.inp",
        "*STEP\n*STATIC\n*CONTACT FILE,GLOBAL=YES\nCSTRESS\n*END STEP\n",
        "不支持选项", "*CONTACT FILE 的未知选项应报错");
    expect_contact_output_error(
        "ct_err_file_nset.inp",
        "*STEP\n*STATIC\n*CONTACT FILE,NSET=NOPE\nCSTRESS\n*END STEP\n",
        "不存在的节点集合", "*CONTACT FILE 的未知 NSET 应报错");
    expect_contact_output_error(
        "ct_err_file_freq.inp",
        "*STEP\n*STATIC\n*CONTACT FILE,FREQUENCY=-1\nCSTRESS\n*END STEP\n",
        "FREQUENCY", "*CONTACT FILE 的非法频率应报错");
    expect_contact_output_error(
        "ct_err_file_output.inp",
        "*STEP\n*STATIC\n*CONTACT FILE,OUTPUT=2D\nCSTRESS\n*END STEP\n",
        "OUTPUT=3D", "*CONTACT FILE 的 OUTPUT=2D 应报错");
    expect_contact_output_error(
        "ct_err_file_empty.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\n*END STEP\n", "缺少输出分量行",
        "*CONTACT FILE 缺少分量行应报错");
    expect_contact_output_error(
        "ct_err_file_dup.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\nCSTRESS\n"
        "*CONTACT FILE\nCDISP\n*END STEP\n", "重复定义",
        "*CONTACT FILE 重复定义应报错");
    expect_contact_output_error(
        "ct_err_contact_dynamic.inp",
        "*STEP\n*DYNAMIC\n0.1,1.\n*CONTACT PRINT\nCDIS\n*END STEP\n",
        "静力分析步", "*CONTACT PRINT 在动力步应报错");
    expect_contact_output_error(
        "ct_err_contact_freq.inp",
        "*STEP\n*FREQUENCY\n1\n*CONTACT FILE\nCSTRESS\n*END STEP\n",
        "静力分析步", "*CONTACT FILE 在频率步应报错");

    {
        char prefix_block[16384];
        CT_REQUIRE(snprintf(prefix_block, sizeof(prefix_block),
                            "%s%s%s%s%s"
                            "*CONTACT PRINT\nCDIS\n"
                            "*STEP\n*STATIC\n*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS,
                            CT_BOUNDARY_STACK, CT_PROPERTIES,
                            CT_CONTACT_NORMAL) <
                       (int)sizeof(prefix_block),
                   "构造步外接触输出输入失败");
        expect_parse_error("ct_err_contact_outside.inp", prefix_block,
                           "静力分析步",
                           "*CONTACT PRINT 位于分析步外应报错");
    }
    {
        char no_contact[16384];
        CT_REQUIRE(snprintf(no_contact, sizeof(no_contact),
                            "%s%s%s%s"
                            "*STEP\n*STATIC\n*CONTACT FILE\nCSTRESS\n"
                            "*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS,
                            CT_BOUNDARY_STACK, CT_PROPERTIES) <
                       (int)sizeof(no_contact),
                   "构造无接触对输出输入失败");
        expect_parse_error("ct_err_contact_no_pair.inp", no_contact,
                           "需要定义 *CONTACT PAIR",
                           "无接触对的接触输出请求应报错");
    }
}

/*
 * 测试接触结果在 DAT 与 FRD 中的块格式和数值一致性（无摩擦法向接触）。
 */
void test_contact_output_blocks(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char frd_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT\nCDIS,CSTR\n"
                        "*CONTACT FILE\nCDISP,CSTRESS\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触输出块输入失败");
    status = run_contact_case("ct_output_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4,
             "接触输出测试应产生四条从节点状态");
    snprintf(path, sizeof(path), "%s/ct_output_normal", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    CT_CHECK(file_contains(dat_path, "contact status") &&
                 file_contains(dat_path,
                               "relative contact displacement (slave node,"
                               "normal,tang1,tang2) for all contact elements") &&
                 file_contains(dat_path,
                               "contact stress (slave node,press,tang1,tang2)"
                               " for all contact elements"),
             "DAT 应保留接触状态表并包含 CDIS 与 CSTR 接触输出块标题");
    CT_CHECK(file_contains(frd_path, " -4  CONTACT     6    1") &&
                 file_contains(frd_path, " -5  COPEN       1    1    0    0") &&
                 file_contains(frd_path, " -5  CSLIP1      1    1    0    0") &&
                 file_contains(frd_path, " -5  CSLIP2      1    1    0    0") &&
                 file_contains(frd_path, " -5  CPRESS      1    1    0    0") &&
                 file_contains(frd_path, " -5  CSHEAR1     1    1    0    0") &&
                 file_contains(frd_path, " -5  CSHEAR2     1    1    0    0"),
             "FRD 应包含 CONTACT 块及六个规定分量名");
    CT_CHECK(dat_contact_lookup(dat_path,
                                "relative contact displacement (slave node",
                                0, NULL, 0) == 4 &&
                 dat_contact_lookup(dat_path,
                                    "contact stress (slave node", 0, NULL,
                                    0) == 4,
             "DAT 接触位移与接触应力块应各有四个从节点行");
    CT_CHECK(count_frd_contact_rows(frd_path) == 4,
             "FRD CONTACT 块应包含四个从节点行");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *contact = &result.contact_statuses[i];
        ccx_int node_id = model.nodes[contact->slave_node_index].id;
        double row[6];
        double dat[3];

        CT_CHECK(dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave node",
                                    node_id, dat, 1) == 1 &&
                     fabs(dat[0] - contact->gap) < 1.0e-4 &&
                     fabs(dat[1] - contact->local_relative[0]) < 1.0e-4 &&
                     fabs(dat[2] - contact->local_relative[1]) < 1.0e-4,
                 "DAT CDIS 行应输出从节点间隙与局部相对位移");
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "contact stress (slave node", node_id,
                                    dat, 1) == 1 &&
                     fabs(dat[0] - contact->pressure) < 1.0e-4 &&
                     fabs(dat[1] - contact->local_traction[0]) < 1.0e-4 &&
                     fabs(dat[2] - contact->local_traction[1]) < 1.0e-4,
                 "DAT CSTR 行应输出从节点压力与局部切向应力");
        CT_CHECK(frd_contact_row(frd_path, node_id, row) == 1 &&
                     fabs(row[0] - contact->gap) < 1.0e-4 &&
                     fabs(row[1] - contact->local_relative[0]) < 1.0e-4 &&
                     fabs(row[2] - contact->local_relative[1]) < 1.0e-4 &&
                     fabs(row[3] - contact->pressure) < 1.0e-4 &&
                     fabs(row[4] - contact->local_traction[0]) < 1.0e-4 &&
                     fabs(row[5] - contact->local_traction[1]) < 1.0e-4,
                 "FRD CONTACT 行应按六分量输出间隙、局部滑移、压力与局部剪切");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试未接触从节点的零应力/间隙输出以及 NSET、SLAVE、MASTER 过滤。
 */
void test_contact_output_inactive_and_filters(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char frd_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *extra_nset = "*NSET,NSET=NSLAV2\n9,10,11,12,13\n";
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV2\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
    const CcxContactStatus *inactive = NULL;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,SLAVE=SSLAV,MASTER=SMAST\n"
                        "CDIS,CSTR\n"
                        "*CONTACT FILE\nCDISP,CSTRESS\n*END STEP\n",
                        CT_STACK_PREFIX, extra_nset, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES, contact) <
                       (int)sizeof(text),
               "构造未接触从节点输出输入失败");
    status = run_contact_case("ct_output_inactive.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 5,
             "五节点从面应产生五条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        if (model.nodes[result.contact_statuses[i].slave_node_index].id ==
            13) {
            inactive = &result.contact_statuses[i];
        }
    }
    CT_REQUIRE(inactive != NULL, "应找到节点 13 的接触状态");
    CT_CHECK(inactive->active == 0 && inactive->gap > 0.9 &&
                 inactive->pressure == 0.0 &&
                 inactive->local_traction[0] == 0.0 &&
                 inactive->local_traction[1] == 0.0,
             "节点 13 应处于分离状态且压力和局部切向应力为零");
    snprintf(path, sizeof(path), "%s/ct_output_inactive", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    CT_CHECK(count_frd_contact_rows(frd_path) == 5 &&
                 dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave node",
                                    0, NULL, 0) == 5,
             "未过滤时 FRD 与 DAT 应输出全部五个从节点");
    {
        double row[6];
        double dat[3];
        CT_CHECK(frd_contact_row(frd_path, 13, row) == 1 &&
                     fabs(row[0] - inactive->gap) < 1.0e-4 &&
                     fabs(row[1] - inactive->local_relative[0]) < 1.0e-4 &&
                     fabs(row[2] - inactive->local_relative[1]) < 1.0e-4 &&
                     row[3] == 0.0 && row[4] == 0.0 && row[5] == 0.0,
                 "未接触从节点 FRD 行应输出间隙且压力/剪切为零");
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave node",
                                    13, dat, 1) == 1 &&
                     fabs(dat[0] - inactive->gap) < 1.0e-4,
                 "未接触从节点 DAT CDIS 行应输出间隙");
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "contact stress (slave node", 13, dat,
                                    1) == 1 &&
                     dat[0] == 0.0 && dat[1] == 0.0 && dat[2] == 0.0,
                 "未接触从节点 DAT CSTR 行应输出零压力和零剪切");
    }

    snprintf(spec.contact_file_nset, sizeof(spec.contact_file_nset),
             "NSLAV");
    snprintf(spec.contact_print_slave, sizeof(spec.contact_print_slave),
             "SMAST");
    spec.contact_print_master[0] = '\0';
    snprintf(path, sizeof(path), "%s/ct_output_filter_nomatch",
             g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    {
        double filtered[6];
        CT_CHECK(count_frd_contact_rows(frd_path) == 4 &&
                     frd_contact_row(frd_path, 13, filtered) == 0,
                 "CONTACT FILE 的 NSET 过滤应排除节点 13");
    }
    CT_CHECK(dat_contact_lookup(dat_path,
                                "contact stress (slave node", 0, NULL,
                                0) == 0 &&
                 dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave "
                                    "node", 0, NULL, 0) == 0,
             "不匹配的 SLAVE 面过滤应输出零行接触打印块");
    snprintf(spec.contact_print_slave, sizeof(spec.contact_print_slave),
             "SSLAV");
    snprintf(spec.contact_print_master, sizeof(spec.contact_print_master),
             "SMAST");
    snprintf(path, sizeof(path), "%s/ct_output_filter_match", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(dat_contact_lookup(dat_path,
                                "contact stress (slave node", 0, NULL,
                                0) == 5 &&
                 dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave "
                                    "node", 0, NULL, 0) == 5,
             "匹配的 SLAVE/MASTER 面过滤应保留全部五个从节点");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试摩擦滑动接触状态的局部切向应力、相对滑移及 DAT/FRD 输出分量。
 */
void test_contact_output_friction_sliding(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char frd_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *boundary =
        "*BOUNDARY\nNBASE,1,3\n"
        "*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n"
        "*BOUNDARY\nNYFIX,2,2\nNTOPCUBE,1,1,0.2\n";
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n"
        "*FRICTION\n0.5,10000.\n";
    int sliding_count = 0;
    int nonzero_shear = 0;
    int nonzero_slip = 0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT\nCDIS,CSTR\n"
                        "*CONTACT FILE\nCDISP,CSTRESS\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, boundary,
                        CT_PROPERTIES, contact) < (int)sizeof(text),
               "构造摩擦滑动输出输入失败");
    status = run_contact_case("ct_output_sliding.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "摩擦滑动应产生四条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double expected_t1 =
            state->traction[0] * state->tangent1[0] +
            state->traction[1] * state->tangent1[1] +
            state->traction[2] * state->tangent1[2];
        double expected_t2 =
            state->traction[0] * state->tangent2[0] +
            state->traction[1] * state->tangent2[1] +
            state->traction[2] * state->tangent2[2];
        double expected_r1 =
            state->relative_displacement[0] * state->tangent1[0] +
            state->relative_displacement[1] * state->tangent1[1] +
            state->relative_displacement[2] * state->tangent1[2];
        double expected_r2 =
            state->relative_displacement[0] * state->tangent2[0] +
            state->relative_displacement[1] * state->tangent2[1] +
            state->relative_displacement[2] * state->tangent2[2];

        CT_CHECK(state->active == 1 &&
                     fabs(sqrt(state->tangent1[0] * state->tangent1[0] +
                               state->tangent1[1] * state->tangent1[1] +
                               state->tangent1[2] * state->tangent1[2]) -
                          1.0) < 1.0e-10 &&
                     fabs(sqrt(state->tangent2[0] * state->tangent2[0] +
                               state->tangent2[1] * state->tangent2[1] +
                               state->tangent2[2] * state->tangent2[2]) -
                          1.0) < 1.0e-10,
                 "滑动接触局部切向基应保持单位化");
        CT_CHECK(fabs(state->local_traction[0] - expected_t1) < 1.0e-8 &&
                     fabs(state->local_traction[1] - expected_t2) < 1.0e-8 &&
                     fabs(state->local_relative[0] - expected_r1) < 1.0e-8 &&
                     fabs(state->local_relative[1] - expected_r2) < 1.0e-8,
                 "滑动接触局部量应为整体量在局部切向基上的投影");
        if (state->stick == 0 && state->slip > 0.0) {
            ++sliding_count;
        }
        if (fabs(state->local_traction[0]) > 0.1 ||
            fabs(state->local_traction[1]) > 0.1) {
            ++nonzero_shear;
        }
        if (fabs(state->local_relative[0]) > 0.01 ||
            fabs(state->local_relative[1]) > 0.01) {
            ++nonzero_slip;
        }
    }
    CT_CHECK(sliding_count > 0 && nonzero_shear > 0 && nonzero_slip > 0,
             "位移控制摩擦接触应进入滑动并产生非零局部剪切/滑移分量");
    snprintf(path, sizeof(path), "%s/ct_output_sliding", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        ccx_int node_id = model.nodes[state->slave_node_index].id;
        double row[6];
        double dat[3];

        CT_CHECK(dat_contact_lookup(dat_path,
                                    "contact stress (slave node", node_id,
                                    dat, 1) == 1 &&
                     fabs(dat[0] - state->pressure) < 1.0e-3 &&
                     fabs(dat[1] - state->local_traction[0]) < 1.0e-3 &&
                     fabs(dat[2] - state->local_traction[1]) < 1.0e-3,
                 "滑动接触 DAT CSTR 应输出压力和局部切向应力");
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave node",
                                    node_id, dat, 1) == 1 &&
                     fabs(dat[0] - state->gap) < 1.0e-4 &&
                     fabs(dat[1] - state->local_relative[0]) < 1.0e-3 &&
                     fabs(dat[2] - state->local_relative[1]) < 1.0e-3,
                 "滑动接触 DAT CDIS 应输出间隙和局部切向相对位移");
        CT_CHECK(frd_contact_row(frd_path, node_id, row) == 1 &&
                     fabs(row[0] - state->gap) < 1.0e-4 &&
                     fabs(row[1] - state->local_relative[0]) < 1.0e-3 &&
                     fabs(row[2] - state->local_relative[1]) < 1.0e-3 &&
                     fabs(row[3] - state->pressure) < 1.0e-3 &&
                     fabs(row[4] - state->local_traction[0]) < 1.0e-3 &&
                     fabs(row[5] - state->local_traction[1]) < 1.0e-3,
                 "滑动接触 FRD CONTACT 行应输出局部切向剪切和滑移");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
