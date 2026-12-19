#include "test_solids_common.h"
#include "output.h"

/*
 * 阶段161 FRD 输出修复测试：检查节点总应变/机械应变块按旧程序约定将
 * 工程剪应变转换为张量剪应变（除以 2），法向应变保持不变，以及 20 节点
 * 砖单元 FRD 网格连接按 0..11,16..19,12..15 的旧输出次序写出。
 */
#define S161_NODES                                                            \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                  \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                  \
    "9,0.5,0,0\n10,1,0.5,0\n11,0.5,1,0\n12,0,0.5,0\n"                       \
    "13,0.5,0,1\n14,1,0.5,1\n15,0.5,1,1\n16,0,0.5,1\n"                      \
    "17,0,0,0.5\n18,1,0,0.5\n19,1,1,0.5\n20,0,1,0.5\n"
#define S161_ELEMENT                                                          \
    "*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"                                     \
    "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20\n"
#define S161_BOTTOM_FIX                                                       \
    "1,1,3\n2,1,3\n3,1,3\n4,1,3\n"                                          \
    "9,1,3\n10,1,3\n11,1,3\n12,1,3\n"
#define S161_TOP_SHEAR                                                        \
    "5,1,1,0.01\n6,1,1,0.01\n7,1,1,0.01\n8,1,1,0.01\n"                      \
    "13,1,1,0.01\n14,1,1,0.01\n15,1,1,0.01\n16,1,1,0.01\n"

/*
 * 读取 FRD 文件中指定结果块指定节点的 6 个分量。
 * path：FRD 文件路径；block：块名（如 TOSTRAIN/MESTRAIN）；node_id：节点号；
 * values：输出 6 个分量；返回值：找到返回 1，否则返回 0。
 */
static int s161_read_frd_values(const char *path, const char *block,
                                int node_id, double values[6])
{
    FILE *file = fopen(path, "r");
    char line[512];
    int in_block = 0;
    int found = 0;
    int i;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            in_block = strstr(line, block) != NULL;
            continue;
        }
        if (strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            continue;
        }
        if (!in_block || strncmp(line, " -1", 3) != 0) {
            continue;
        }
        if (atoi(line + 3) != node_id) {
            continue;
        }
        for (i = 0; i < 6; ++i) {
            char field[13];
            memcpy(field, line + 13 + 12 * i, 12);
            field[12] = '\0';
            values[i] = atof(field);
        }
        found = 1;
        break;
    }
    fclose(file);
    return found;
}

/*
 * 读取 FRD 网格段第一个 20 节点单元的头和连接节点号。
 * path：FRD 文件路径；nodes：输出连接节点号数组；返回节点数量，失败返回 0。
 */
static int s161_read_first_frd_element(const char *path, int nodes[20])
{
    FILE *file = fopen(path, "r");
    char line[512];
    int in_elements = 0;
    int started = 0;
    int count = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, "    3C", 6) == 0) {
            in_elements = 1;
            continue;
        }
        if (!in_elements) {
            continue;
        }
        if (strncmp(line, " -1", 3) == 0) {
            if (started) {
                break;
            }
            started = 1;
            continue;
        }
        if (started && strncmp(line, " -2", 3) == 0 && count < 20) {
            int offset;
            for (offset = 3; offset < (int)strlen(line) && count < 20;
                 offset += 10) {
                char field[11];
                size_t length = strlen(line);
                size_t available;

                if ((size_t)offset >= length) {
                    break;
                }
                available = length - (size_t)offset;
                if (available > 10) {
                    available = 10;
                }
                memcpy(field, line + offset, available);
                field[available] = '\0';
                if (field[0] == '\0' || field[0] == '\n') {
                    continue;
                }
                nodes[count++] = atoi(field);
            }
            if (count >= 20) {
                break;
            }
        }
        if (started && strncmp(line, " -3", 3) == 0) {
            break;
        }
    }
    fclose(file);
    return count;
}

/*
 * 检查 C3D20R 剪切算例的 FRD 应变张量转换与连接输出次序。
 */
void test_stage161_frd_strain_and_connectivity(void)
{
    static const char *const input =
        S161_NODES S161_ELEMENT
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\n" S161_BOTTOM_FIX
        "*STEP\n*STATIC\n*BOUNDARY\n" S161_TOP_SHEAR
        "*EL FILE\nE,ME\n*END STEP\n";
    static const int expected_order[20] = {
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10,
        11, 12, 17, 18, 19, 20, 13, 14, 15, 16
    };
    static const char *const blocks[2] = {"TOSTRAIN", "MESTRAIN"};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[1024];
    char frd_path[1100];
    double max_normal_diff = 0.0;
    double max_shear_diff = 0.0;
    double max_full_shear_diff = 0.0;
    double max_internal_shear = 0.0;
    int element_nodes[20];
    int node_rows = 0;
    int node_internal;
    int i;
    int block;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage161_shear.inp", input, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(result.nodal_strain != NULL,
                  "静态结果应包含节点总应变/机械应变");
    snprintf(base, sizeof(base), "%s/stage161_shear", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);

    for (i = 0; i < (int)model.node_count; ++i) {
        if (fabs(result.nodal_strain[(size_t)i * 6 + 4]) >
            max_internal_shear) {
            max_internal_shear =
                fabs(result.nodal_strain[(size_t)i * 6 + 4]);
        }
    }
    SOLID_CHECK(max_internal_shear > 1.0e-4,
                "剪切边界条件应产生非零工程剪应变");
    for (block = 0; block < 2; ++block) {
        int block_rows = 0;
        for (i = 0; i < (int)model.node_count; ++i) {
            double values[6];
            const double *strain;
            int node_id = (int)model.nodes[i].id;

            node_internal = (int)ccx_model_find_node(&model, node_id);
            if (node_internal < 0) {
                SOLID_CHECK(0, "模型节点索引查找失败");
                continue;
            }
            if (!s161_read_frd_values(frd_path, blocks[block], node_id,
                                      values)) {
                SOLID_CHECK(0, "FRD 应变块缺少节点数据");
                continue;
            }
            ++block_rows;
            strain = &result.nodal_strain[(size_t)node_internal * 6];
            for (int c = 0; c < 3; ++c) {
                double diff = fabs(values[c] - strain[c]);
                if (diff > max_normal_diff) {
                    max_normal_diff = diff;
                }
            }
            {
                double diff_xy = fabs(values[3] - 0.5 * strain[3]);
                double diff_yz = fabs(values[4] - 0.5 * strain[5]);
                double diff_zx = fabs(values[5] - 0.5 * strain[4]);
                double eng_xy = fabs(values[3] - strain[3]);
                double eng_yz = fabs(values[4] - strain[5]);
                double eng_zx = fabs(values[5] - strain[4]);

                if (diff_xy > max_shear_diff) max_shear_diff = diff_xy;
                if (diff_yz > max_shear_diff) max_shear_diff = diff_yz;
                if (diff_zx > max_shear_diff) max_shear_diff = diff_zx;
                if (eng_xy > max_full_shear_diff) {
                    max_full_shear_diff = eng_xy;
                }
                if (eng_yz > max_full_shear_diff) {
                    max_full_shear_diff = eng_yz;
                }
                if (eng_zx > max_full_shear_diff) {
                    max_full_shear_diff = eng_zx;
                }
            }
        }
        SOLID_CHECK(block_rows == (int)model.node_count,
                    "FRD 应变块应包含全部 20 个节点");
        if (block == 0) {
            node_rows = block_rows;
        }
    }
    SOLID_CHECK(node_rows == 20 && max_normal_diff < 1.0e-8,
                "FRD 应变法向分量应与内部应变一致且节点数完整");
    SOLID_CHECK(max_shear_diff < 1.0e-8,
                "FRD TOSTRAIN/MESTRAIN 剪应变应为内部工程剪应变的一半");
    SOLID_CHECK(max_full_shear_diff > 1.0e-5,
                "FRD 剪应变不应直接输出未折半的工程剪应变");
    SOLID_CHECK(!s161_read_frd_values(frd_path, "STRESS", 1, (double[6]){0}),
                "未请求应力时 FRD 不应存在 STRESS 块");

    SOLID_CHECK(s161_read_first_frd_element(frd_path, element_nodes) == 20,
                "FRD 应读取到完整 20 节点砖单元连接");
    for (i = 0; i < 20; ++i) {
        SOLID_CHECK(element_nodes[i] == expected_order[i],
                    "FRD 20 节点砖单元连接次序应为 0..11,16..19,12..15");
    }
    SOLID_CHECK(element_nodes[12] == 17 && element_nodes[16] == 13 &&
                    element_nodes[12] != 13,
                "FRD 连接输出应交换 13..16 与 17..20 组而非保持输入次序");

    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
