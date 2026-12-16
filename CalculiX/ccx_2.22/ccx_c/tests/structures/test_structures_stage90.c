#include "test_structures_common.h"
#include "output.h"

/* 单个 C3D8 立方体、固定底面 FIX 与顶面节点 5～8 的基础输入。 */
static const char *const stage90_cube =
    "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
    "*NSET,NSET=FIX\n1,2,3,4\n"
    "*BOUNDARY\nFIX,1,3\n";

/*
 * 判断文本文件是否包含指定子串。
 * path：文件路径；needle：待查找子串。
 * 返回值：文件可读且包含子串返回 1，否则返回 0。
 */
static int stage90_file_contains(const char *path, const char *needle)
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
 * 从 .dat 文件中查找总计块标题后的三分量数值。
 * path：.dat 路径；values：输出三个分量。
 * 返回值：找到并解析成功返回 1，否则返回 0。
 */
static int read_stage90_total(const char *path, double values[3])
{
    FILE *file = fopen(path, "r");
    char line[512];
    int found_title = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (!found_title) {
            if (strstr(line, "total force (fx,fy,fz)") != NULL) {
                found_title = 1;
            }
            continue;
        }
        if (sscanf(line, "%lf %lf %lf", &values[0], &values[1],
                   &values[2]) == 3) {
            fclose(file);
            return 1;
        }
    }
    fclose(file);
    return 0;
}

/*
 * 检查单个加权分布耦合静力解与等效节点载荷模型一致，并检查
 * *NODE PRINT,TOTALS=YES/ONLY 的输出块与数值。
 */
void test_stage90_dcoup_static_and_totals(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char text[6144];
    char base[1024];
    char reference[6144];
    char dat_path[2048];
    double ref_disp;
    double total[3];
    double reaction_sum[3] = {0.0, 0.0, 0.0};
    ccx_int id;
    ccx_int node;
    ccx_int ref_node;
    ccx_int i;
    int c;
    int status;

    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*DISTRIBUTING COUPLING,ELSET=E1\nTOP,1.\n"
             "*NSET,NSET=TOP\n5,6,7,8\n"
             "*SOLID SECTION,ELSET=E1,MATERIAL=MAT\n"
             "*STEP\n*STATIC\n*CLOAD\n262,3,100.\n"
             "*NODE PRINT,NSET=FIX,TOTALS=YES\nRF\n*END STEP\n",
             stage90_cube);
    status = run_structure_case("s90_dcoup_equiv.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_REQUIRE(model.equation_count == 3, "DCOUP3D 应生成 3 条平移方程");
    ref_node = ccx_model_find_node(&model, 262);
    STRUCT_REQUIRE(ref_node != CCX_INDEX_NONE, "参考节点应存在");
    for (i = 0; i < 4; ++i) {
        node = ccx_model_find_node(&model, 5 + i);
        ref_disp = 0.0;
        for (c = 0; c < 4; ++c) {
            ref_disp += result.displacements[
                3 * ccx_model_find_node(&model, 5 + c) + 2];
        }
        ref_disp /= 4.0;
        STRUCT_CHECK(fabs(result.displacements[ref_node * 3 + 2] - ref_disp) <
                  1.0e-9,
              "参考节点位移应等于顶面节点加权平均位移");
        break;
    }
    for (id = 1; id <= 4; ++id) {
        node = ccx_model_find_node(&model, id);
        for (c = 0; c < 3; ++c) {
            reaction_sum[c] += result.reactions[node * 3 + (ccx_int)c];
        }
    }
    STRUCT_CHECK(fabs(reaction_sum[2] + 100.0) < 1.0e-8,
          "固定底面反力合力应与分配载荷平衡");

    snprintf(reference, sizeof(reference),
             "%s*STEP\n*STATIC\n*CLOAD\n5,3,25.\n6,3,25.\n7,3,25.\n"
             "8,3,25.\n*END STEP\n", stage90_cube);
    {
        CcxModel model_ref;
        CcxAnalysisSpec spec_ref;
        CcxStaticResult result_ref;
        CcxError error_ref;

        status = run_structure_case("s90_dcoup_ref.inp", reference,
                                    &model_ref, &spec_ref, &result_ref,
                                    &error_ref);
        STRUCT_REQUIRE(status == CCX_OK, error_ref.message);
        for (id = 1; id <= 8; ++id) {
            ccx_int node_a = ccx_model_find_node(&model, id);
            ccx_int node_b = ccx_model_find_node(&model_ref, id);

            for (c = 0; c < 3; ++c) {
                STRUCT_CHECK(fabs(result.displacements[node_a * 3 + (ccx_int)c] -
                           result_ref.displacements[node_b * 3 +
                                                    (ccx_int)c]) < 1.0e-9,
                      "分布耦合静力解应与等效集中载荷模型一致");
            }
        }
        ccx_static_result_free(&result_ref);
        ccx_analysis_spec_free(&spec_ref);
        ccx_model_free(&model_ref);
    }

    snprintf(base, sizeof(base), "%s/stage90_totals_yes", g_struct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    STRUCT_CHECK(stage90_file_contains(dat_path, "forces (fx,fy,fz) for set FIX and time") &&
              stage90_file_contains(dat_path, "total force (fx,fy,fz) for set FIX"),
          "TOTALS=YES 应同时输出逐节点块和总计块");
    STRUCT_CHECK(read_stage90_total(dat_path, total) &&
              fabs(total[2] + 100.0) < 1.0e-8,
          "总计块 z 分量应等于反力总和 -100");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*DISTRIBUTING COUPLING,ELSET=E1\nTOP,1.\n"
             "*NSET,NSET=TOP\n5,6,7,8\n"
             "*SOLID SECTION,ELSET=E1,MATERIAL=MAT\n"
             "*STEP\n*STATIC\n*CLOAD\n262,3,100.\n"
             "*NODE PRINT,NSET=FIX,TOTALS=ONLY\nRF\n*END STEP\n",
             stage90_cube);
    status = run_structure_case("s90_dcoup_only.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/stage90_totals_only", g_struct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    STRUCT_CHECK(!stage90_file_contains(dat_path, "forces (fx,fy,fz) for set FIX") &&
              stage90_file_contains(dat_path, "total force (fx,fy,fz) for set FIX"),
          "TOTALS=ONLY 应抑制逐节点块仅输出总计块");
    STRUCT_CHECK(read_stage90_total(dat_path, total) &&
              fabs(total[2] + 100.0) < 1.0e-8,
          "TOTALS=ONLY 总计块数值应保持 -100");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查两个分布耦合共享部分从节点时的方程生成、求解和反力平衡。
 */
void test_stage90_dcoup_overlap(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char text[6144];
    double reaction_sum[3] = {0.0, 0.0, 0.0};
    ccx_int i;
    ccx_int node;
    int c;
    int status;

    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n"
             "*ELEMENT,TYPE=DCOUP3D,ELSET=E2\n34,263\n*NODE\n"
             "262,2.,2.,2.\n263,2.,3.,2.\n"
             "*NSET,NSET=N1\n5,6,7,8\n*NSET,NSET=N2\n6,7,8\n"
             "*DISTRIBUTING COUPLING,ELSET=E1\nN1,1.\n"
             "*DISTRIBUTING COUPLING,ELSET=E2\nN2,1.\n"
             "*SOLID SECTION,ELSET=E1,MATERIAL=MAT\n"
             "*SOLID SECTION,ELSET=E2,MATERIAL=MAT\n"
             "*STEP\n*STATIC\n*CLOAD\n262,3,100.\n263,1,50.\n*END STEP\n",
             stage90_cube);
    status = run_structure_case("s90_dcoup_overlap.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_REQUIRE(model.equation_count == 6,
            "两个分布耦合应生成 6 条平移方程");
    for (i = 0; i < 4; ++i) {
        node = ccx_model_find_node(&model, 1 + (ccx_int)i);
        for (c = 0; c < 3; ++c) {
            reaction_sum[c] += result.reactions[node * 3 + (ccx_int)c];
        }
    }
    STRUCT_CHECK(fabs(reaction_sum[0] + 50.0) < 1.0e-8 &&
              fabs(reaction_sum[1]) < 1.0e-8 &&
              fabs(reaction_sum[2] + 100.0) < 1.0e-8,
          "重叠节点双耦合的总反力应等于两参考节点载荷之和");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
