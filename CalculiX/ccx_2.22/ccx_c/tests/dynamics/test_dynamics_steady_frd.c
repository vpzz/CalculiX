#include "test_dynamics_common.h"

/* 单个测试模型中最多保存的 FRD 结果块数量。 */
#define STEADY_FRD_MAX_BLOCKS 64

/* 单个测试模型中最多保存的节点行数量。 */
#define STEADY_FRD_MAX_ROWS 16

/*
 * 稳态频响 FRD 结果块解析结构。
 * 保存块名、前导 1PSTEP/100CL 头字段以及结果行节点号和数值分量。
 */
typedef struct SteadyFrdBlock {
    char name[16];                      /* FRD 块名。 */
    int pstep_counter;                  /* 1PSTEP 块序号。 */
    int pstep_increment;                /* 1PSTEP 增量号。 */
    int pstep_step;                     /* 1PSTEP 分析步号。 */
    int kode_field;                     /* 100CL 第 7 到 11 列整数字段。 */
    int kode;                           /* 100CL 第 58 到 62 列 kode 字段。 */
    double time;                        /* 100CL 频率时间字段。 */
    int header_node_count;              /* 100CL 节点数量字段。 */
    int row_count;                      /* 节点结果行数量。 */
    int node_ids[STEADY_FRD_MAX_ROWS];  /* 节点号。 */
    double values[STEADY_FRD_MAX_ROWS][6]; /* 节点分量数值。 */
} SteadyFrdBlock;

/*
 * 从固定宽度字段中读取整数。
 * line：当前行文本；offset：字段起始列；width：字段宽度。
 * 返回值：解析出的整数值。
 */
static int steady_frd_field_int(const char *line, int offset, int width)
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
static double steady_frd_field_double(const char *line, int offset, int width)
{
    char buffer[32];

    memcpy(buffer, line + offset, (size_t)width);
    buffer[width] = '\0';
    return strtod(buffer, NULL);
}

/*
 * 解析稳态频响 FRD 文件中的全部结果块。
 * path：FRD 文件路径；blocks：输出块数组；capacity：数组容量；
 * count：输出块数量。解析失败或块数超过容量返回 0，成功返回 1。
 */
static int steady_frd_parse_file(const char *path, SteadyFrdBlock *blocks,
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
    SteadyFrdBlock *current = NULL;
    int total = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, "    1PSTEP", 10) == 0) {
            pstep_counter = steady_frd_field_int(line, 24, 12);
            pstep_increment = steady_frd_field_int(line, 36, 12);
            pstep_step = steady_frd_field_int(line, 48, 12);
            continue;
        }
        if (strncmp(line, "  100CL", 7) == 0) {
            kode_field = steady_frd_field_int(line, 7, 5);
            time = steady_frd_field_double(line, 12, 12);
            header_nodes = steady_frd_field_int(line, 24, 12);
            kode = steady_frd_field_int(line, 58, 5);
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
        if (!in_block) {
            continue;
        }
        if (strncmp(line, " -5", 3) == 0) {
            continue;
        }
        if (strncmp(line, " -1", 3) == 0) {
            int length = (int)strlen(line);
            int fields;
            int component;

            if (current->row_count >= STEADY_FRD_MAX_ROWS) {
                fclose(file);
                return 0;
            }
            while (length > 0 &&
                   (line[length - 1] == '\n' || line[length - 1] == '\r')) {
                --length;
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
                steady_frd_field_int(line, 3, 10);
            for (component = 0; component < fields; ++component) {
                current->values[current->row_count][component] =
                    steady_frd_field_double(line, 13 + 12 * component, 12);
            }
            ++current->row_count;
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
static int steady_frd_close(double actual, double expected)
{
    return fabs(actual - expected) <= 1.0e-4 * fabs(expected) + 1.0e-8;
}

/*
 * 计算测试用期望幅值与相位（度），采用与旧程序一致的象限规则。
 * real、imag：复分量实部、虚部；magnitude、phase：输出幅值、相位。
 */
static void steady_frd_expected_magnitude_phase(double real, double imag,
                                                double *magnitude,
                                                double *phase)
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
static int steady_frd_write_and_parse(const CcxModel *model,
                                      const CcxAnalysisSpec *spec,
                                      const CcxSteadyStateResult *result,
                                      const CcxEigenResult *modes,
                                      const char *base_name,
                                      SteadyFrdBlock *blocks, int capacity,
                                      int *count, CcxError *error)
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
    if (!steady_frd_parse_file(path, blocks, capacity, count)) {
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
static void steady_frd_check_header(const SteadyFrdBlock *block,
                                    const CcxModel *model, int counter,
                                    ccx_int kode_value, double time,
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
 * 检查 FRD 三分量向量块与节点状态数组是否一致。
 * block：解析块；model：模型；values：节点状态数组；stride：每节点数值数；
 * offset：分量偏移；description：断言说明。
 */
static void steady_frd_check_vector_block(const SteadyFrdBlock *block,
                                          const CcxModel *model,
                                          const double *values, size_t stride,
                                          size_t offset,
                                          const char *description)
{
    size_t i;
    int c;

    for (i = 0; i < (size_t)model->node_count; ++i) {
        DYN_CHECK(block->node_ids[i] == (int)model->nodes[i].id,
                  description);
        for (c = 0; c < 3; ++c) {
            DYN_CHECK(
                steady_frd_close(block->values[i][c],
                                 values[i * stride + offset + (size_t)c]),
                description);
        }
    }
}

/*
 * 检查 FRD 六分量应力或应变块与线性弹性节点结果是否一致。应变块的
 * 剪分量按旧 FRD 约定取内部工程剪应变的一半。
 * block：解析块；model：模型；result：线性弹性结果；strain：1 检查应变，
 * 0 检查应力；description：断言说明。
 */
static void steady_frd_check_tensor_block(const SteadyFrdBlock *block,
                                          const CcxModel *model,
                                          const CcxStaticResult *result,
                                          int strain, const char *description)
{
    size_t i;
    int c;

    for (i = 0; i < (size_t)model->node_count; ++i) {
        double expected[6];
        DYN_CHECK(block->node_ids[i] == (int)model->nodes[i].id,
                  description);
        if (strain) {
            const double *value = &result->nodal_strain[i * 6];
            expected[0] = value[0];
            expected[1] = value[1];
            expected[2] = value[2];
            expected[3] = 0.5 * value[3];
            expected[4] = 0.5 * value[5];
            expected[5] = 0.5 * value[4];
        } else {
            const double *value = &result->nodal_stress[i * 6];
            expected[0] = value[0];
            expected[1] = value[1];
            expected[2] = value[2];
            expected[3] = value[3];
            expected[4] = value[5];
            expected[5] = value[4];
        }
        for (c = 0; c < 6; ++c) {
            DYN_CHECK(steady_frd_close(block->values[i][c], expected[c]),
                      description);
        }
    }
}

/*
 * 检查 FRD PDISP 块的幅值/相位数值与复位移数组一致。
 * block：解析块；model：模型；real、imag：按 6 分量存放的复位移实部、虚部；
 * description：断言说明。
 */
static void steady_frd_check_pdisp_block(const SteadyFrdBlock *block,
                                         const CcxModel *model,
                                         const double *real,
                                         const double *imag,
                                         const char *description)
{
    size_t i;
    int c;

    for (i = 0; i < (size_t)model->node_count; ++i) {
        DYN_CHECK(block->node_ids[i] == (int)model->nodes[i].id,
                  description);
        for (c = 0; c < 3; ++c) {
            double magnitude;
            double phase;

            steady_frd_expected_magnitude_phase(
                real[i * 6 + (size_t)c], imag[i * 6 + (size_t)c],
                &magnitude, &phase);
            DYN_CHECK(steady_frd_close(block->values[i][c], magnitude),
                      description);
            DYN_CHECK(steady_frd_close(block->values[i][3 + c], phase),
                      description);
        }
    }
}

/*
 * 运行一个单自由度稳态频响相位测试并检查 PDISP 块。
 * name：测试输入文件名；range：频率数据行；body：载荷/阻尼文本；
 * base_name：输出基础名；mode：相位场景编号。
 */
static void steady_frd_sdof_phase_case(const char *name, const char *range,
                                       const char *body, const char *base_name,
                                       int mode)
{
    static const char *const sdof_base =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    SteadyFrdBlock blocks[STEADY_FRD_MAX_BLOCKS];
    int block_count = 0;
    ccx_int l;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
                         "*STEP\n*STEADY STATE DYNAMICS\n%s\n%s"
                         "*NODE FILE\nPU\n*END STEP\n",
                         sdof_base, range, body) < (int)sizeof(text),
                "构造单自由度稳态 FRD 输入失败");
    status = run_steady_case(name, text, &model, &spec, &result, &modes,
                             &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 2,
                "单自由度相位测试应产生两个频率点");
    status = steady_frd_write_and_parse(&model, &spec, &result, &modes,
                                        base_name, blocks,
                                        STEADY_FRD_MAX_BLOCKS, &block_count,
                                        &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(block_count == 2, "仅请求 PU 时每个频率点应写一个 PDISP 块");
    for (l = 0; l < result.frequency_count; ++l) {
        SteadyFrdBlock *block = &blocks[l];
        size_t base = (size_t)l * (size_t)model.node_count * 6;
        double real = result.displacements_real[base];
        double imag = result.displacements_imag[base];
        double magnitude;
        double phase;

        DYN_REQUIRE(strcmp(block->name, "PDISP") == 0,
                    "单自由度输出块应为 PDISP");
        steady_frd_check_header(block, &model, (int)l + 1,
                                modes.mode_count + l + 1,
                                result.frequencies[l],
                                "PDISP 记录头字段应正确");
        steady_frd_check_pdisp_block(
            block, &model, &result.displacements_real[base],
            &result.displacements_imag[base],
            "PDISP 幅值和相位应与复位移一致");
        if (l == 0) {
            DYN_REQUIRE(block->node_ids[0] == 1,
                        "PDISP 应输出模型节点 1");
            steady_frd_expected_magnitude_phase(real, imag, &magnitude,
                                                &phase);
            if (mode == 1) {
                DYN_CHECK(real > 0.0 && imag < 0.0 && phase < 0.0,
                          "共振频率以下实载荷应得到实部正、虚部负、相位负");
            } else if (mode == 2) {
                DYN_CHECK(real < 0.0 && imag < 0.0 && phase > 180.0,
                          "共振频率以上实载荷应得到第三象限相位且大于 180 度");
            } else if (mode == 3) {
                DYN_CHECK(fabs(real) < 1.0e-10 && imag > 0.0 &&
                              fabs(phase - 90.0) < 1.0e-9,
                          "无阻尼纯虚载荷实部为零时相位应为正 90 度");
            } else if (mode == 4) {
                DYN_CHECK(fabs(real) < 1.0e-10 && imag < 0.0 &&
                              fabs(phase + 90.0) < 1.0e-9,
                          "无阻尼负虚载荷实部为零时相位应为负 90 度");
            } else if (mode == 5) {
                DYN_CHECK(magnitude < 1.0e-10 && phase == 0.0 &&
                              block->values[0][0] < 1.0e-10 &&
                              block->values[0][3] == 0.0,
                          "幅值小于阈值时相位应输出零");
            }
        }
    }
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查稳态频响 PDISP 块的幅值、相位象限、零值与纯虚数边界。
 */
void test_steady_frd_pdisp_phases(void)
{
    steady_frd_sdof_phase_case(
        "steady_frd_phase_below.inp", "1.,2.,2,1.",
        "*CLOAD\n1,1,1.\n*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n",
        "steady_frd_phase_below", 1);
    steady_frd_sdof_phase_case(
        "steady_frd_phase_above.inp", "8.,9.,2,1.",
        "*CLOAD\n1,1,1.\n*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n",
        "steady_frd_phase_above", 2);
    steady_frd_sdof_phase_case(
        "steady_frd_phase_imag_pos.inp", "1.,2.,2,1.",
        "*CLOAD,LOAD CASE=2\n1,1,1.\n",
        "steady_frd_phase_imag_pos", 3);
    steady_frd_sdof_phase_case(
        "steady_frd_phase_imag_neg.inp", "1.,2.,2,1.",
        "*CLOAD,LOAD CASE=2\n1,1,-1.\n",
        "steady_frd_phase_imag_neg", 4);
    steady_frd_sdof_phase_case(
        "steady_frd_phase_tiny.inp", "1.,2.,2,1.",
        "*CLOAD\n1,1,1.e-12\n*CLOAD,LOAD CASE=2\n1,1,1.e-12\n",
        "steady_frd_phase_tiny", 5);
}

/*
 * 检查稳态频响仅请求 PU 与 E 时的 FRD 块顺序、数值以及与 DAT 打印块共存。
 */
void test_steady_frd_minimal_order(void)
{
    static const char *const truss_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,1.5,2,1.\n"
        "*CLOAD\n2,1,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*NODE FILE\nPU\n"
        "*EL FILE\nE\n"
        "*NODE PRINT,NSET=NALL\nU,ROT,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*END STEP\n";
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    SteadyFrdBlock blocks[STEADY_FRD_MAX_BLOCKS];
    int block_count = 0;
    ccx_int l;
    int status;

    status = run_steady_case("steady_frd_minimal.inp", truss_input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 2,
                "桁架最小 FRD 算例应产生两个频率点");
    snprintf(base, sizeof(base), "%s/steady_frd_minimal", g_dyn_workdir);
    status = steady_frd_write_and_parse(
        &model, &spec, &result, &modes, "steady_frd_minimal", blocks,
        STEADY_FRD_MAX_BLOCKS, &block_count, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(block_count == 6,
                "PU 与 E 请求应在每个频率点写出 TOSTRAIN/TOSTRAII/PDISP");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path, "displacements (vx,vy,vz)") &&
                  file_contains(dat_path, "stresses (elem") &&
                  file_contains(dat_path, "strains (elem"),
              "稳态文件输出不应破坏同一步的 DAT 打印块");
    DYN_CHECK(file_contains(frd_path, " -4  TOSTRAIN    6    1") &&
                  file_contains(frd_path, " -4  TOSTRAII    6    1") &&
                  file_contains(frd_path, " -4  PDISP       6    1") &&
                  file_contains(frd_path, " -5  MAG1        1   12    1    0") &&
                  file_contains(frd_path, " -5  PHA3        1   12    6    0") &&
                  file_contains(frd_path, " -5  EXY         1    4    1    2"),
              "稳态 FRD 应包含标准 TOSTRAIN/TOSTRAII/PDISP 块头和分量行");
    for (l = 0; l < result.frequency_count; ++l) {
        size_t base_index = (size_t)(3 * l);
        size_t disp_base = (size_t)l * (size_t)model.node_count * 6;
        CcxStaticResult real_eval;
        CcxStaticResult imag_eval;
        SteadyFrdBlock *strain_real = &blocks[base_index];
        SteadyFrdBlock *strain_imag = &blocks[base_index + 1];
        SteadyFrdBlock *pdisp = &blocks[base_index + 2];

        DYN_REQUIRE(strcmp(strain_real->name, "TOSTRAIN") == 0 &&
                        strcmp(strain_imag->name, "TOSTRAII") == 0 &&
                        strcmp(pdisp->name, "PDISP") == 0,
                    "每频率点块顺序应为 TOSTRAIN、TOSTRAII、PDISP");
        steady_frd_check_header(strain_real, &model,
                                (int)base_index + 1,
                                modes.mode_count + l + 1,
                                result.frequencies[l],
                                "TOSTRAIN 记录头字段应正确");
        steady_frd_check_header(strain_imag, &model,
                                (int)base_index + 2,
                                modes.mode_count + l + 1,
                                result.frequencies[l],
                                "TOSTRAII 记录头字段应正确");
        steady_frd_check_header(pdisp, &model, (int)base_index + 3,
                                modes.mode_count + l + 1,
                                result.frequencies[l],
                                "PDISP 记录头字段应正确");
        ccx_static_result_init(&real_eval);
        ccx_static_result_init(&imag_eval);
        status = ccx_analysis_evaluate_linear_results(
            &model, &spec, &result.displacements_real[disp_base], &real_eval,
            &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analysis_evaluate_linear_results(
            &model, &spec, &result.displacements_imag[disp_base], &imag_eval,
            &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        steady_frd_check_tensor_block(
            strain_real, &model, &real_eval, 1,
            "TOSTRAIN 应与实部位移线性结果一致");
        steady_frd_check_tensor_block(
            strain_imag, &model, &imag_eval, 1,
            "TOSTRAII 应与虚部位移线性结果一致");
        steady_frd_check_pdisp_block(
            pdisp, &model, &result.displacements_real[disp_base],
            &result.displacements_imag[disp_base],
            "PDISP 应与复位移一致");
        ccx_static_result_free(&real_eval);
        ccx_static_result_free(&imag_eval);
    }
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查立方体稳态频响请求 U/ROT/RF/PU 与 E/S/NOE 时的全部 FRD 块、
 * 分量数值、剪切应变折半转换和块顺序。
 */
void test_steady_frd_solid_components(void)
{
    static const char *const solid_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n3\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.2,0.4,2,1.\n"
        "*CLOAD\n5,1,1.\n6,2,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,1.,0.001\n"
        "*NODE FILE\nU,ROT,RF,PU\n"
        "*EL FILE\nE,S,NOE\n"
        "*END STEP\n";
    static const char *const block_names[11] = {
        "DISP", "ROT", "STRESS", "TOSTRAIN", "FORC",
        "DISPI", "ROTI", "STRESSI", "TOSTRAII", "FORCI", "PDISP"
    };
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    SteadyFrdBlock blocks[STEADY_FRD_MAX_BLOCKS];
    int block_count = 0;
    ccx_int l;
    int status;
    double max_shear = 0.0;

    status = run_steady_case("steady_frd_solid.inp", solid_input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 2,
                "立方体稳态 FRD 算例应产生两个频率点");
    status = steady_frd_write_and_parse(
        &model, &spec, &result, &modes, "steady_frd_solid", blocks,
        STEADY_FRD_MAX_BLOCKS, &block_count, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(block_count == 22,
                "每个频率点应写出 11 个节点/单元结果块");
    snprintf(frd_path, sizeof(frd_path), "%s/steady_frd_solid.frd",
             g_dyn_workdir);
    DYN_CHECK(file_contains(frd_path, " -4  DISPI       4    1") &&
                  file_contains(frd_path, " -4  ROTI        4    1") &&
                  file_contains(frd_path, " -4  FORCI       4    1") &&
                  file_contains(frd_path, " -4  STRESSI     6    1") &&
                  file_contains(frd_path, " -4  TOSTRAII    6    1"),
              "稳态 FRD 应包含实部/虚部位移、转角、反力、应力和应变块");
    for (l = 0; l < result.frequency_count; ++l) {
        size_t disp_base = (size_t)l * (size_t)model.node_count * 6;
        size_t block_base = (size_t)(11 * l);
        CcxStaticResult real_eval;
        CcxStaticResult imag_eval;
        int k;
        size_t i;

        for (k = 0; k < 11; ++k) {
            DYN_REQUIRE(strcmp(blocks[block_base + (size_t)k].name,
                               block_names[k]) == 0,
                        "稳态 FRD 块顺序应与实部/虚部约定一致");
            steady_frd_check_header(&blocks[block_base + (size_t)k], &model,
                                    (int)(block_base + (size_t)k) + 1,
                                    modes.mode_count + l + 1,
                                    result.frequencies[l],
                                    "各稳态 FRD 块记录头字段应正确");
        }
        steady_frd_check_vector_block(
            &blocks[block_base], &model, &result.displacements_real[disp_base],
            6, 0, "DISP 应与实部位移一致");
        steady_frd_check_vector_block(
            &blocks[block_base + 1], &model,
            &result.displacements_real[disp_base], 6, 3,
            "ROT 应与实部转角一致");
        steady_frd_check_vector_block(
            &blocks[block_base + 4], &model,
            &result.reactions_real[disp_base], 6, 0,
            "FORC 应与实部反力一致");
        steady_frd_check_vector_block(
            &blocks[block_base + 5], &model, &result.displacements_imag[disp_base],
            6, 0, "DISPI 应与虚部位移一致");
        steady_frd_check_vector_block(
            &blocks[block_base + 6], &model,
            &result.displacements_imag[disp_base], 6, 3,
            "ROTI 应与虚部转角一致");
        steady_frd_check_vector_block(
            &blocks[block_base + 9], &model,
            &result.reactions_imag[disp_base], 6, 0,
            "FORCI 应与虚部反力一致");
        ccx_static_result_init(&real_eval);
        ccx_static_result_init(&imag_eval);
        status = ccx_analysis_evaluate_linear_results(
            &model, &spec, &result.displacements_real[disp_base], &real_eval,
            &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analysis_evaluate_linear_results(
            &model, &spec, &result.displacements_imag[disp_base], &imag_eval,
            &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        steady_frd_check_tensor_block(
            &blocks[block_base + 2], &model, &real_eval, 0,
            "STRESS 应与实部位移节点平均应力一致");
        steady_frd_check_tensor_block(
            &blocks[block_base + 3], &model, &real_eval, 1,
            "TOSTRAIN 应与实部位移节点平均应变一致且剪分量折半");
        steady_frd_check_tensor_block(
            &blocks[block_base + 7], &model, &imag_eval, 0,
            "STRESSI 应与虚部位移节点平均应力一致");
        steady_frd_check_tensor_block(
            &blocks[block_base + 8], &model, &imag_eval, 1,
            "TOSTRAII 应与虚部位移节点平均应变一致且剪分量折半");
        steady_frd_check_pdisp_block(
            &blocks[block_base + 10], &model,
            &result.displacements_real[disp_base],
            &result.displacements_imag[disp_base],
            "PDISP 应与复位移一致");
        for (i = 0; i < (size_t)model.node_count; ++i) {
            double s3 = fabs(real_eval.nodal_strain[i * 6 + 3]);
            double s4 = fabs(real_eval.nodal_strain[i * 6 + 4]);
            double s5 = fabs(real_eval.nodal_strain[i * 6 + 5]);

            if (s3 > max_shear) {
                max_shear = s3;
            }
            if (s4 > max_shear) {
                max_shear = s4;
            }
            if (s5 > max_shear) {
                max_shear = s5;
            }
        }
        ccx_static_result_free(&real_eval);
        ccx_static_result_free(&imag_eval);
    }
    DYN_CHECK(max_shear > 1.0e-9,
              "立方体切向载荷应产生非零剪应变以验证剪分量折半转换");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查稳态频响 FRD 输出的错误边界、无文件请求输出、非稳态 PU 校验、
 * 分析入口不支持分量校验和输出文件打开失败处理。
 */
void test_steady_frd_errors_and_write_failure(void)
{
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const static_pu_step =
        "*STEP\n*STATIC\n1.,1.\n*NODE FILE\nPU\n*END STEP\n";
    static const char *const steady_nt_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.\n"
        "*NODE FILE\nNT\n*END STEP\n";
    static const char *const steady_peeq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.\n"
        "*EL FILE\nPEEQ\n*END STEP\n";
    static const char *const steady_freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.\n"
        "*NODE FILE,FREQUENCY=1\nU\n*END STEP\n";
    static const char *const steady_empty_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.\n"
        "*NODE FILE\n*END STEP\n";
    static const char *const nofile_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.,2,1.\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*END STEP\n";
    static const char *const plain_steady =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.,2,1.\n"
        "*CLOAD\n2,1,1.\n"
        "*END STEP\n";
    static const char *const static_step =
        "*STEP\n*STATIC\n1.,1.\n*END STEP\n";
    char text[4096];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    SteadyFrdBlock blocks[STEADY_FRD_MAX_BLOCKS];
    int block_count = 0;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         static_pu_step) < (int)sizeof(text),
                "构造静力 PU 错误输入失败");
    expect_parse_error("steady_frd_static_pu.inp", text, "PU",
                       "非稳态 *NODE FILE 的 PU 应明确报错");
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         steady_nt_step) < (int)sizeof(text),
                "构造稳态 NT 错误输入失败");
    expect_parse_error("steady_frd_nt.inp", text, "NT",
                       "稳态 *NODE FILE 的 NT 应明确报错");
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         steady_peeq_step) < (int)sizeof(text),
                "构造稳态 PEEQ 错误输入失败");
    expect_parse_error("steady_frd_peeq.inp", text, "PEEQ",
                       "稳态 *EL FILE 的 PEEQ 应明确报错");
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         steady_freq_step) < (int)sizeof(text),
                "构造稳态 FREQUENCY 错误输入失败");
    expect_parse_error("steady_frd_freq.inp", text, "FREQUENCY",
                       "稳态文件输出 FREQUENCY 选项应明确报错");
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         steady_empty_step) < (int)sizeof(text),
                "构造稳态空文件块错误输入失败");
    expect_parse_error("steady_frd_empty.inp", text, "数据行",
                       "稳态空 *NODE FILE 块应明确报错");

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         nofile_step) < (int)sizeof(text),
                "构造无文件请求稳态输入失败");
    status = run_steady_case("steady_frd_nofile.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = steady_frd_write_and_parse(
        &model, &spec, &result, &modes, "steady_frd_nofile", blocks,
        STEADY_FRD_MAX_BLOCKS, &block_count, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(block_count == 0, "无文件请求时不应写出任何结果块");
    snprintf(path, sizeof(path), "%s/steady_frd_nofile.frd", g_dyn_workdir);
    DYN_CHECK(file_contains(path, " 9999"),
              "无文件请求时 FRD 仍应写出网格和结束标记");
    snprintf(base, sizeof(base), "%s/no_such_directory/steady_frd_bad",
             g_dyn_workdir);
    ccx_error_init(&error);
    status = ccx_output_write_steady_state_results(&model, &spec, &result,
                                                   &modes, base, &error);
    DYN_CHECK(status != CCX_OK && error.code == CCX_ERR_IO,
              "输出目录不存在时稳态结果写出应返回 IO 错误");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                         plain_steady) < (int)sizeof(text),
                "构造分析入口校验输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case("steady_frd_entry_nt.inp", text, &model, &spec,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    spec.node_file_nt = 1;
    ccx_steady_state_result_init(&result);
    ccx_eigen_result_init(&modes);
    status = ccx_analyze_steady_state(&model, &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "文件或接触") != NULL,
              "稳态频响分析入口应明确拒绝 *NODE FILE NT 请求");
    free_steady_case(&model, &spec, &result, &modes);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case("steady_frd_entry_peeq.inp", text, &model, &spec,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    spec.el_file_peeq = 1;
    ccx_steady_state_result_init(&result);
    ccx_eigen_result_init(&modes);
    status = ccx_analyze_steady_state(&model, &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "文件或接触") != NULL,
              "稳态频响分析入口应明确拒绝 *EL FILE PEEQ 请求");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base, static_step) <
                    (int)sizeof(text),
                "构造非稳态 PU 模型校验输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case("steady_frd_validate_pu.inp", text, &model, &spec,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    spec.node_file_pu = 1;
    status = ccx_analysis_validate_model(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "PU") != NULL,
              "模型校验应明确拒绝非稳态 *NODE FILE PU 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
