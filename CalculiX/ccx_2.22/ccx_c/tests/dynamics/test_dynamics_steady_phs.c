#include "test_dynamics_common.h"

/* 单个测试模型中最多保存的 FRD 结果块数量。 */
#define PHS_FRD_MAX_BLOCKS 64

/* 单个测试模型中最多保存的节点行数量。 */
#define PHS_FRD_MAX_ROWS 16

/* *EL FILE,PHS 输出占用的 FRD 结果块每节点数值分量数量。 */
#define PHS_FRD_COMPONENTS 12

/*
 * 稳态频响 FRD 结果块解析结构。
 * 保存块名、1PSTEP/100CL 头字段、分量行文本以及节点行的 12 个分量数值。
 */
typedef struct PhsFrdBlock {
    char name[16];                      /* FRD 块名。 */
    int pstep_counter;                  /* 1PSTEP 块序号。 */
    int pstep_increment;                /* 1PSTEP 增量号。 */
    int pstep_step;                     /* 1PSTEP 分析步号。 */
    int kode_field;                     /* 100CL 第 7 到 11 列整数字段。 */
    int kode;                           /* 100CL 第 58 到 62 列 kode 字段。 */
    double time;                        /* 100CL 频率时间字段。 */
    int header_node_count;              /* 100CL 节点数量字段。 */
    int row_count;                      /* 节点结果行数量。 */
    int continuation_count;             /* 第二数据行（-2）数量。 */
    int comp_count;                     /* 分量说明行（-5）数量。 */
    char comp_lines[PHS_FRD_COMPONENTS][80]; /* 分量说明行原文。 */
    int node_ids[PHS_FRD_MAX_ROWS];     /* 节点号。 */
    double values[PHS_FRD_MAX_ROWS][PHS_FRD_COMPONENTS]; /* 节点分量数值。 */
} PhsFrdBlock;

/*
 * 从固定宽度字段中读取整数。
 * line：当前行文本；offset：字段起始列；width：字段宽度。
 * 返回值：解析出的整数值。
 */
static int phs_field_int(const char *line, int offset, int width)
{
    char buffer[32];

    memcpy(buffer, line + offset, (size_t)width);
    buffer[width] = '\0';
    return (int)strtol(buffer, NULL, 10);
}

/*
 * 从固定宽度字段中读取浮点数。
 * line：当前行文本；offset：字段起始列；width：字段宽度。
 * 返回值：解析出的浮点值。
 */
static double phs_field_double(const char *line, int offset, int width)
{
    char buffer[32];

    memcpy(buffer, line + offset, (size_t)width);
    buffer[width] = '\0';
    return strtod(buffer, NULL);
}

/*
 * 去掉行尾换行符与回车符并返回剩余长度。
 * line：待处理行（就地修改）。
 * 返回值：去掉行尾换行后的长度。
 */
static int phs_trim_line(char *line)
{
    int length = (int)strlen(line);

    while (length > 0 &&
           (line[length - 1] == '\n' || line[length - 1] == '\r')) {
        line[--length] = '\0';
    }
    return length;
}

/*
 * 解析稳态频响 FRD 文件中的全部结果块，包括两行（-1 与 -2）12 分量行。
 * path：FRD 文件路径；blocks：输出块数组；capacity：数组容量；
 * count：输出块数量。解析失败或块数超过容量返回 0，成功返回 1。
 */
static int phs_parse_file(const char *path, PhsFrdBlock *blocks,
                          int capacity, int *count)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int pstep_counter = 0;
    int pstep_increment = 0;
    int pstep_step = 0;
    int kode_field = 0;
    int kode = 0;
    double time = 0.0;
    int header_nodes = 0;
    int in_block = 0;
    PhsFrdBlock *current = NULL;
    int total = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, "    1PSTEP", 10) == 0) {
            pstep_counter = phs_field_int(line, 24, 12);
            pstep_increment = phs_field_int(line, 36, 12);
            pstep_step = phs_field_int(line, 48, 12);
            continue;
        }
        if (strncmp(line, "  100CL", 7) == 0) {
            kode_field = phs_field_int(line, 7, 5);
            time = phs_field_double(line, 12, 12);
            header_nodes = phs_field_int(line, 24, 12);
            kode = phs_field_int(line, 58, 5);
            continue;
        }
        if (strncmp(line, " -4", 3) == 0) {
            if (total >= capacity) {
                fclose(file);
                return 0;
            }
            current = &blocks[total];
            memset(current, 0, sizeof(*current));
            if (sscanf(line + 3, "%15s", current->name) != 1) {
                fclose(file);
                return 0;
            }
            current->pstep_counter = pstep_counter;
            current->pstep_increment = pstep_increment;
            current->pstep_step = pstep_step;
            current->kode_field = kode_field;
            current->kode = kode;
            current->time = time;
            current->header_node_count = header_nodes;
            in_block = 1;
            continue;
        }
        if (!in_block || current == NULL) {
            continue;
        }
        if (strncmp(line, " -5", 3) == 0) {
            int length;

            if (current->comp_count >= PHS_FRD_COMPONENTS) {
                fclose(file);
                return 0;
            }
            length = phs_trim_line(line);
            if (length >= 80) {
                length = 79;
            }
            memcpy(current->comp_lines[current->comp_count], line,
                   (size_t)length);
            current->comp_lines[current->comp_count][length] = '\0';
            ++current->comp_count;
            continue;
        }
        if (strncmp(line, " -1", 3) == 0) {
            int length;
            int fields;
            int component;

            if (current->row_count >= PHS_FRD_MAX_ROWS) {
                fclose(file);
                return 0;
            }
            length = phs_trim_line(line);
            if (length < 13) {
                fclose(file);
                return 0;
            }
            fields = (length - 13) / 12;
            if (fields < 1) {
                fclose(file);
                return 0;
            }
            if (fields > 6) {
                fields = 6;
            }
            current->node_ids[current->row_count] =
                phs_field_int(line, 3, 10);
            for (component = 0; component < fields; ++component) {
                current->values[current->row_count][component] =
                    phs_field_double(line, 13 + 12 * component, 12);
            }
            ++current->row_count;
            continue;
        }
        if (strncmp(line, " -2", 3) == 0) {
            int length;
            int fields;
            int component;

            if (current->row_count == 0) {
                fclose(file);
                return 0;
            }
            length = phs_trim_line(line);
            if (length < 13) {
                fclose(file);
                return 0;
            }
            fields = (length - 13) / 12;
            if (fields < 1 || fields > 6) {
                fclose(file);
                return 0;
            }
            for (component = 0; component < fields; ++component) {
                current->values[current->row_count - 1][6 + component] =
                    phs_field_double(line, 13 + 12 * component, 12);
            }
            ++current->continuation_count;
            continue;
        }
        if (strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            current = NULL;
            ++total;
            continue;
        }
    }
    fclose(file);
    *count = total;
    return 1;
}

/*
 * 判断 FRD 打印数值与内部结果是否一致。
 * actual：FRD 解析值；expected：内部期望值。
 * 返回值：一致返回 1，否则返回 0。
 */
static int phs_close(double actual, double expected)
{
    return fabs(actual - expected) <= 1.0e-4 * fabs(expected) + 1.0e-8;
}

/*
 * 计算稳态应力分量的期望幅值与相位（度），采用与 PDISP 相同的
 * 幅值/相位规则（幅值小于 1e-10 相位为零、实部绝对值小于 1e-10 相位为
 * 正负 90 度、其余按 atan(虚部/实部) 并在实部为负时加 180 度）。
 * real、imag：复分量实部、虚部；magnitude、phase：输出幅值、相位。
 */
static void phs_expected_magnitude_phase(double real, double imag,
                                         double *magnitude, double *phase)
{
    double mag = sqrt(real * real + imag * imag);

    *magnitude = mag;
    if (mag < 1.0e-10) {
        *phase = 0.0;
    } else if (fabs(real) < 1.0e-10) {
        *phase = (imag > 0.0) ? 90.0 : -90.0;
    } else {
        double angle = atan(imag / real) * 180.0 / 3.14159265358979323846;

        if (real < 0.0) {
            angle += 180.0;
        }
        *phase = angle;
    }
}

/*
 * 写出稳态频响结果并解析 FRD 文件。
 * model、spec、result、modes：稳态频响结果对象；base_name：不含目录的
 * 输出文件基础名；blocks、capacity、count：FRD 解析输出；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int phs_write_and_parse(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               const CcxSteadyStateResult *result,
                               const CcxEigenResult *modes,
                               const char *base_name, PhsFrdBlock *blocks,
                               int capacity, int *count, CcxError *error)
{
    char base[1024];
    char path[1100];
    int status;

    snprintf(base, sizeof(base), "%s/%s", g_dyn_workdir, base_name);
    status = ccx_output_write_steady_state_results(model, spec, result, modes,
                                                   base, error);
    if (status != CCX_OK) {
        return status;
    }
    snprintf(path, sizeof(path), "%s.frd", base);
    if (!phs_parse_file(path, blocks, capacity, count)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "解析稳态频响 FRD 文件失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 检查单个 FRD 块记录头字段。
 * block：解析块；model：模型；counter：期望块序号；kode_value：期望 kode；
 * time：期望频率时间；description：断言说明。
 */
static void phs_check_header(const PhsFrdBlock *block, const CcxModel *model,
                             int counter, ccx_int kode_value, double time,
                             const char *description)
{
    DYN_CHECK(block->pstep_counter == counter &&
                  block->pstep_increment == 0 && block->pstep_step == 2,
              description);
    DYN_CHECK(block->kode_field == 100 + (int)kode_value &&
                  block->kode == (int)kode_value,
              description);
    DYN_CHECK(fabs(block->time - time) <=
                  1.0e-4 * fabs(time) + 1.0e-8,
              description);
    DYN_CHECK(block->header_node_count == (int)model->node_count &&
                  block->row_count == (int)model->node_count,
              description);
}

/*
 * 检查 PSTRESS 块头、12 个分量说明行与节点行格式。
 * block：解析块；description：断言说明。
 */
static void phs_check_pstress_headers(const PhsFrdBlock *block,
                                      const char *description)
{
    static const char *const expected_lines[12] = {
        " -5  MAGXX       1   14    1    1",
        " -5  MAGYY       1   14    2    2",
        " -5  MAGZZ       1   14    3    3",
        " -5  MAGXY       1   14    1    2",
        " -5  MAGYZ       1   14    2    3",
        " -5  MAGZX       1   14    3    1",
        " -5  PHAXX       1   14    1    1",
        " -5  PHAYY       1   14    2    2",
        " -5  PHAZZ       1   14    3    3",
        " -5  PHAXY       1   14    1    2",
        " -5  PHAYZ       1   14    2    3",
        " -5  PHAZX       1   14    3    1"
    };
    int i;

    DYN_CHECK(strcmp(block->name, "PSTRESS") == 0,
              "结果块名应为 PSTRESS");
    DYN_CHECK(block->comp_count == 12,
              "PSTRESS 块应包含 12 个分量说明行");
    for (i = 0; i < 12; ++i) {
        DYN_CHECK(i < block->comp_count &&
                      strcmp(block->comp_lines[i], expected_lines[i]) == 0,
                  description);
    }
}

/*
 * 检查 PSTRESS 块的幅值/相位数值与实部/虚部线性弹性节点应力一致，
 * 并检查每节点两行（-1 与 -2 续行）的节点号与节点顺序。
 * block：解析块；model：模型；real_eval、imag_eval：实部/虚部线性结果；
 * description：断言说明。
 */
static void phs_check_pstress_block(const PhsFrdBlock *block,
                                    const CcxModel *model,
                                    const CcxStaticResult *real_eval,
                                    const CcxStaticResult *imag_eval,
                                    const char *description)
{
    static const int component_order[6] = {0, 1, 2, 3, 5, 4};
    int i;
    int c;

    DYN_CHECK(block->continuation_count == (int)model->node_count,
              description);
    for (i = 0; i < (int)model->node_count; ++i) {
        DYN_CHECK(block->node_ids[i] == (int)model->nodes[i].id,
                  description);
        for (c = 0; c < 6; ++c) {
            size_t component = (size_t)component_order[c];
            double magnitude;
            double phase;

            phs_expected_magnitude_phase(
                real_eval->nodal_stress[(size_t)i * 6 + component],
                imag_eval->nodal_stress[(size_t)i * 6 + component],
                &magnitude, &phase);
            DYN_CHECK(phs_close(block->values[i][c], magnitude),
                      description);
            DYN_CHECK(phs_close(block->values[i][6 + c], phase),
                      description);
        }
    }
}

/*
 * 运行一个稳态频响 FRD 幅相相位测试场景并检查 PSTRESS 块。
 * name：输入文件名；base_name：输出基础名；range：频率数据行；
 * body：载荷/阻尼文本；mode：场景编号（1 共振下实载、2 共振上实载、
 * 3 正虚载纯虚部、4 负虚载纯虚部、5 微小载荷零幅值）。
 */
static void phs_truss_phase_case(const char *name, const char *base_name,
                                 const char *range, const char *body,
                                 int mode)
{
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    char text[4096];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    PhsFrdBlock blocks[PHS_FRD_MAX_BLOCKS];
    int block_count = 0;
    ccx_int l;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
                         "*STEP\n*STEADY STATE DYNAMICS\n%s\n%s"
                         "*EL FILE\nPHS\n*END STEP\n",
                         truss_base, range, body) < (int)sizeof(text),
                "构造单自由度桁架稳态 PSTRESS 输入失败");
    status = run_steady_case(name, text, &model, &spec, &result, &modes,
                             &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 2,
                "桁架相位测试应产生两个频率点");
    status = phs_write_and_parse(&model, &spec, &result, &modes, base_name,
                                 blocks, PHS_FRD_MAX_BLOCKS, &block_count,
                                 &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(block_count == 2,
                "仅请求 PHS 时每个频率点应写一个 PSTRESS 块");
    snprintf(frd_path, sizeof(frd_path), "%s/%s.frd", g_dyn_workdir,
             base_name);
    DYN_CHECK(count_lines_with(frd_path, " -4  PSTRESS    12    1") == 2,
              "FRD 应包含两个 PSTRESS 块头");
    for (l = 0; l < result.frequency_count; ++l) {
        PhsFrdBlock *block = &blocks[l];
        size_t disp_base = (size_t)l * (size_t)model.node_count * 6;
        CcxAnalysisSpec eval_spec = spec;
        CcxStaticResult real_eval;
        CcxStaticResult imag_eval;
        double re;
        double im;

        DYN_REQUIRE(strcmp(block->name, "PSTRESS") == 0,
                    "单自由度输出块应为 PSTRESS");
        phs_check_header(block, &model, (int)l + 1,
                         modes.mode_count + l + 1, result.frequencies[l],
                         "PSTRESS 记录头字段应正确");
        phs_check_pstress_headers(block,
                                  "PSTRESS 分量行格式应与旧程序一致");
        eval_spec.step_time = result.frequencies[l];
        ccx_static_result_init(&real_eval);
        ccx_static_result_init(&imag_eval);
        status = ccx_analysis_evaluate_linear_results(
            &model, &eval_spec, &result.displacements_real[disp_base],
            &real_eval, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analysis_evaluate_linear_results(
            &model, &eval_spec, &result.displacements_imag[disp_base],
            &imag_eval, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        phs_check_pstress_block(
            block, &model, &real_eval, &imag_eval,
            "PSTRESS 幅值相位应与 STRESS/STRESSI 对应的节点应力一致");
        re = real_eval.nodal_stress[0];
        im = imag_eval.nodal_stress[0];
        if (l == 0) {
            int c;
            if (mode == 1) {
                DYN_CHECK(re > 0.0 && im < 0.0 &&
                              block->values[0][6] < 0.0 &&
                              block->values[0][0] > 0.0,
                          "共振频率以下实载荷应力应实部正、虚部负、相位负");
            } else if (mode == 2) {
                DYN_CHECK(re < 0.0 && im < 0.0 &&
                              block->values[0][6] > 180.0 &&
                              block->values[0][0] > 0.0,
                          "共振频率以上实载荷应力应第三象限且相位大于 180 度");
            } else if (mode == 3) {
                DYN_CHECK(fabs(re) < 1.0e-10 && im > 0.0 &&
                              fabs(block->values[0][6] - 90.0) < 1.0e-4,
                          "纯正虚载荷应力相位应为正 90 度");
            } else if (mode == 4) {
                DYN_CHECK(fabs(re) < 1.0e-10 && im < 0.0 &&
                              fabs(block->values[0][6] + 90.0) < 1.0e-4,
                          "纯负虚载荷应力相位应为负 90 度");
            } else if (mode == 5) {
                DYN_CHECK(block->values[0][0] < 1.0e-10 &&
                              block->values[0][6] == 0.0,
                          "幅值小于阈值时应力相位应输出零");
            }
            for (c = 1; c < 6; ++c) {
                DYN_CHECK(fabs(block->values[0][c]) < 1.0e-10 &&
                              block->values[0][6 + c] == 0.0,
                          "桁架非轴向应力分量应输出零幅值和零相位");
            }
        }
        ccx_static_result_free(&real_eval);
        ccx_static_result_free(&imag_eval);
    }
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查稳态频响 PSTRESS 的幅值、相位象限、零值、纯虚数和阈值规则。
 */
void test_steady_phs_truss_phases(void)
{
    phs_truss_phase_case(
        "steady_phs_below.inp", "steady_phs_below", "1.,2.,2,1.",
        "*CLOAD\n2,1,1.\n*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n", 1);
    phs_truss_phase_case(
        "steady_phs_above.inp", "steady_phs_above", "20.,25.,2,1.",
        "*CLOAD\n2,1,1.\n*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n", 2);
    phs_truss_phase_case(
        "steady_phs_imag_pos.inp", "steady_phs_imag_pos", "1.,2.,2,1.",
        "*CLOAD,LOAD CASE=2\n2,1,1.\n", 3);
    phs_truss_phase_case(
        "steady_phs_imag_neg.inp", "steady_phs_imag_neg", "1.,2.,2,1.",
        "*CLOAD,LOAD CASE=2\n2,1,-1.\n", 4);
    phs_truss_phase_case(
        "steady_phs_tiny.inp", "steady_phs_tiny", "1.,2.,2,1.",
        "*CLOAD\n2,1,1.e-17\n*CLOAD,LOAD CASE=2\n2,1,1.e-17\n", 5);
}

/*
 * 构造立方体稳态频响输入文本，附加指定的 *NODE FILE 与 *EL FILE 块。
 * text：输出缓冲区；size：缓冲区大小；node_file：节点文件请求文本（可为
 * 空串）；el_file：单元文件请求文本；返回值：成功返回 1，缓冲区不足返回 0。
 */
static int phs_build_cube_text(char *text, size_t size,
                               const char *node_file, const char *el_file)
{
    int length = snprintf(
        text, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n*BOUNDARY\n2,1,3\n"
        "*BOUNDARY\n3,1,3\n*BOUNDARY\n4,1,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n3\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.2,0.4,2,1.\n"
        "*CLOAD\n5,1,1.\n6,2,1.\n"
        "*CLOAD,LOAD CASE=2\n5,2,0.5\n6,3,0.5\n"
        "*MODAL DAMPING,RAYLEIGH\n,,1.,0.001\n"
        "%s%s"
        "*END STEP\n",
        node_file, el_file);
    return length > 0 && (size_t)length < size;
}

/*
 * 检查立方体稳态频响同时请求 U/ROT/RF/PU 与 E/S/PHS 时的全部 FRD 块顺序、
 * 记录头、分量说明行、PSTRESS 12 分量数值以及与 STRESS/STRESSI 的一致性。
 */
void test_steady_phs_solid_components(void)
{
    static const char *const block_names[12] = {
        "DISP", "ROT", "STRESS", "TOSTRAIN", "FORC",
        "DISPI", "ROTI", "STRESSI", "TOSTRAII", "FORCI", "PDISP",
        "PSTRESS"
    };
    static const char *const node_file = "*NODE FILE\nU,ROT,RF,PU\n";
    static const char *const el_file = "*EL FILE\nE,S,PHS\n";
    static const int component_order[6] = {0, 1, 2, 3, 5, 4};
    char text[4096];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    PhsFrdBlock blocks[PHS_FRD_MAX_BLOCKS];
    int block_count = 0;
    ccx_int l;
    int status;
    double max_complex_stress = 0.0;

    DYN_REQUIRE(phs_build_cube_text(text, sizeof(text), node_file, el_file),
                "构建立方体稳态 PSTRESS 输入失败");
    status = run_steady_case("steady_phs_solid.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 2,
                "立方体稳态 PSTRESS 算例应产生两个频率点");
    status = phs_write_and_parse(&model, &spec, &result, &modes,
                                 "steady_phs_solid", blocks,
                                 PHS_FRD_MAX_BLOCKS, &block_count, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(block_count == 24,
                "每频率点应写出 12 个节点/单元结果块（含 PSTRESS）");
    snprintf(frd_path, sizeof(frd_path), "%s/steady_phs_solid.frd",
             g_dyn_workdir);
    DYN_CHECK(count_lines_with(frd_path, " -4  PSTRESS    12    1") == 2,
              "FRD 每个频率点应写一个 PSTRESS 块头");
    DYN_CHECK(file_contains(frd_path, " -5  MAGXX       1   14    1    1") &&
                  file_contains(frd_path, " -5  PHAZX       1   14    3    1"),
              "PSTRESS 应包含全部幅值与相位分量说明行");
    for (l = 0; l < result.frequency_count; ++l) {
        size_t disp_base = (size_t)l * (size_t)model.node_count * 6;
        size_t block_base = (size_t)(12 * l);
        CcxAnalysisSpec eval_spec = spec;
        CcxStaticResult real_eval;
        CcxStaticResult imag_eval;
        int k;
        int i;
        int c;

        for (k = 0; k < 12; ++k) {
            DYN_REQUIRE(strcmp(blocks[block_base + (size_t)k].name,
                               block_names[k]) == 0,
                        "稳态 FRD 块顺序应与约定一致且 PSTRESS 位于末尾");
            phs_check_header(&blocks[block_base + (size_t)k], &model,
                             (int)(block_base + (size_t)k) + 1,
                             modes.mode_count + l + 1,
                             result.frequencies[l],
                             "各稳态 FRD 块记录头字段应正确");
        }
        phs_check_pstress_headers(
            &blocks[block_base + 11],
            "立方体 PSTRESS 分量行格式应与旧程序一致");
        eval_spec.step_time = result.frequencies[l];
        ccx_static_result_init(&real_eval);
        ccx_static_result_init(&imag_eval);
        status = ccx_analysis_evaluate_linear_results(
            &model, &eval_spec, &result.displacements_real[disp_base],
            &real_eval, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analysis_evaluate_linear_results(
            &model, &eval_spec, &result.displacements_imag[disp_base],
            &imag_eval, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        phs_check_pstress_block(
            &blocks[block_base + 11], &model, &real_eval, &imag_eval,
            "立方体 PSTRESS 应与实部/虚部节点应力换算一致");
        for (i = 0; i < (int)model.node_count; ++i) {
            for (c = 0; c < 6; ++c) {
                size_t component = (size_t)component_order[c];
                double re = real_eval.nodal_stress[(size_t)i * 6 + component];
                double im = imag_eval.nodal_stress[(size_t)i * 6 + component];
                double magnitude;
                double expected_phase;

                DYN_CHECK(phs_close(
                              blocks[block_base + 11].values[i][c],
                              hypot(blocks[block_base + 2].values[i][c],
                                    blocks[block_base + 7].values[i][c])),
                          "PSTRESS 幅值应与 STRESS/STRESSI 实虚部幅值一致");
                phs_expected_magnitude_phase(re, im, &magnitude,
                                             &expected_phase);
                DYN_CHECK(phs_close(
                              blocks[block_base + 11].values[i][c],
                              magnitude),
                          "PSTRESS 幅值应与实虚部节点应力幅值一致");
                DYN_CHECK(phs_close(
                              blocks[block_base + 11].values[i][6 + c],
                              expected_phase),
                          "PSTRESS 相位应与实虚部节点应力相位一致");
                if (magnitude > max_complex_stress) {
                    max_complex_stress = magnitude;
                }
            }
        }
        ccx_static_result_free(&real_eval);
        ccx_static_result_free(&imag_eval);
    }
    DYN_CHECK(max_complex_stress > 1.0e-6,
              "立方体复载荷应产生非零复应力以验证 PSTRESS 数值");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查稳态频响仅 PHS、S/PHS、NOE/PHS 与 PU/PHS 共存时的块数量、顺序与
 * 数值一致性。
 */
void test_steady_phs_combinations(void)
{
    static const char *const empty_node = "";
    static const char *const pu_node = "*NODE FILE\nPU\n";
    static const char *const only_phs = "*EL FILE\nPHS\n";
    static const char *const s_phs = "*EL FILE\nS,PHS\n";
    static const char *const noe_phs = "*EL FILE\nNOE,PHS\n";
    static const char *const pu_phs = "*EL FILE\nPHS\n";
    static const char *const expected_only[1] = {"PSTRESS"};
    static const char *const expected_s[3] = {"STRESS", "STRESSI",
                                               "PSTRESS"};
    static const char *const expected_pu[2] = {"PDISP", "PSTRESS"};
    char text[4096];
    char base[64];
    struct {
        const char *name;
        const char *node_file;
        const char *el_file;
        const char *const *names;
        int per_frequency;
        int has_stress_blocks;
    } cases[] = {
        {"steady_phs_only", empty_node, only_phs, expected_only, 1, 0},
        {"steady_phs_s", empty_node, s_phs, expected_s, 3, 1},
        {"steady_phs_noe", empty_node, noe_phs, expected_only, 1, 0},
        {"steady_phs_pu", pu_node, pu_phs, expected_pu, 2, 0}
    };
    int case_index;

    for (case_index = 0;
         case_index < (int)(sizeof(cases) / sizeof(cases[0]));
         ++case_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxSteadyStateResult result;
        CcxEigenResult modes;
        CcxError error;
        PhsFrdBlock blocks[PHS_FRD_MAX_BLOCKS];
        int block_count = 0;
        ccx_int l;
        int k;
        int status;

        DYN_REQUIRE(phs_build_cube_text(text, sizeof(text),
                                        cases[case_index].node_file,
                                        cases[case_index].el_file),
                    "构造稳态 PSTRESS 组合输入失败");
        snprintf(base, sizeof(base), "%s.inp", cases[case_index].name);
        status = run_steady_case(base, text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.frequency_count == 2,
                    "组合测试应产生两个频率点");
        status = phs_write_and_parse(
            &model, &spec, &result, &modes, cases[case_index].name, blocks,
            PHS_FRD_MAX_BLOCKS, &block_count, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(block_count == 2 * cases[case_index].per_frequency,
                    "组合请求每频率点应写出规定数量的 FRD 块");
        for (l = 0; l < result.frequency_count; ++l) {
            size_t base_index =
                (size_t)l * (size_t)cases[case_index].per_frequency;
            size_t pstress_index =
                base_index + (size_t)(cases[case_index].per_frequency - 1);
            PhsFrdBlock *pstress = &blocks[pstress_index];
            size_t disp_base = (size_t)l * (size_t)model.node_count * 6;
            CcxAnalysisSpec eval_spec = spec;
            CcxStaticResult real_eval;
            CcxStaticResult imag_eval;

            for (k = 0; k < cases[case_index].per_frequency; ++k) {
                DYN_REQUIRE(strcmp(blocks[base_index + (size_t)k].name,
                                   cases[case_index].names[k]) == 0,
                            "组合请求的块顺序应符合约定");
                phs_check_header(
                    &blocks[base_index + (size_t)k], &model,
                    (int)(base_index + (size_t)k) + 1,
                    modes.mode_count + l + 1, result.frequencies[l],
                    "组合请求各 FRD 块记录头字段应正确");
            }
            phs_check_pstress_headers(
                pstress, "组合请求 PSTRESS 分量行格式应正确");
            eval_spec.step_time = result.frequencies[l];
            ccx_static_result_init(&real_eval);
            ccx_static_result_init(&imag_eval);
            status = ccx_analysis_evaluate_linear_results(
                &model, &eval_spec, &result.displacements_real[disp_base],
                &real_eval, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            status = ccx_analysis_evaluate_linear_results(
                &model, &eval_spec, &result.displacements_imag[disp_base],
                &imag_eval, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            phs_check_pstress_block(
                pstress, &model, &real_eval, &imag_eval,
                "组合请求 PSTRESS 数值应与节点应力一致");
            ccx_static_result_free(&real_eval);
            ccx_static_result_free(&imag_eval);
        }
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查稳态频响 PSTRESS 相关解析拒绝（非稳态/选项）以及输出目录不存在时
 * 的文件写入失败错误处理。
 */
void test_steady_phs_errors_and_write_failure(void)
{
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const static_phs =
        "*STEP\n*STATIC\n1.,1.\n*EL FILE\nPHS\n*END STEP\n";
    static const char *const frequency_phs =
        "*STEP\n*FREQUENCY\n1\n*EL FILE\nPHS\n*END STEP\n";
    static const char *const modal_dynamic_phs =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*EL FILE\nPHS\n*END STEP\n";
    static const char *const steady_nset_phs =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.\n"
        "*EL FILE,NSET=NALL\nPHS\n*END STEP\n";
    static const char *const steady_phs =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.,2,1.\n"
        "*CLOAD\n2,1,1.\n"
        "*EL FILE\nPHS\n*END STEP\n";
    char text[4096];
    char base[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         static_phs) < (int)sizeof(text),
                "构造非稳态 PHS 拒绝输入失败");
    expect_parse_error("steady_phs_static_err.inp", text, "PHS",
                       "静力步 *EL FILE PHS 应明确报错");
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         frequency_phs) < (int)sizeof(text),
                "构造频率步 PHS 拒绝输入失败");
    expect_parse_error("steady_phs_freq_err.inp", text, "PHS",
                       "频率步 *EL FILE PHS 应明确报错");
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         modal_dynamic_phs) < (int)sizeof(text),
                "构造模态动力步 PHS 拒绝输入失败");
    expect_parse_error("steady_phs_modal_err.inp", text, "PHS",
                       "模态动力步 *EL FILE PHS 应明确报错");
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         steady_nset_phs) < (int)sizeof(text),
                "构造稳态 PHS NSET 选项拒绝输入失败");
    expect_parse_error("steady_phs_nset_err.inp", text, "选项",
                       "稳态 *EL FILE,NSET 选项应明确报错");

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         steady_phs) < (int)sizeof(text),
                "构造稳态 PHS 写入失败输入失败");
    status = run_steady_case("steady_phs_write_fail.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/no_such_directory/steady_phs_bad",
             g_dyn_workdir);
    ccx_error_init(&error);
    status = ccx_output_write_steady_state_results(&model, &spec, &result,
                                                   &modes, base, &error);
    DYN_CHECK(status != CCX_OK && error.code == CCX_ERR_IO,
              "输出目录不存在时稳态 PSTRESS 结果写出应返回 IO 错误");
    free_steady_case(&model, &spec, &result, &modes);
}
