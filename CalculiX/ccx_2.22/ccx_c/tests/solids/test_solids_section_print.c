#include "test_solids_common.h"
#include "output.h"
#include <ctype.h>
#include <stdarg.h>

/* 单个 .dat 截面统计块解析结果。 */
typedef struct SectionPrintBlock {
    char surface[128];                /* 表面名称。 */
    double time;                      /* 块标题时间。 */
    double force[3];                  /* 总截面力。 */
    double moment_origin[3];          /* 对原点总力矩。 */
    double center[3];                 /* 重心。 */
    double normal[3];                 /* 平均法向。 */
    double moment_center[3];          /* 绕重心力矩。 */
    double area;                      /* 面积。 */
    double normal_force;              /* 法向力。 */
    double shear_force;               /* 剪力大小。 */
    double torque;                    /* 扭矩。 */
    double bending_moment;            /* 弯矩大小。 */
    int field_mask;                   /* 已解析字段位图。 */
} SectionPrintBlock;

#define SECTION_BLOCK_FORCE 1
#define SECTION_BLOCK_CENTER 2
#define SECTION_BLOCK_MOMENT 4
#define SECTION_BLOCK_SUMMARY 8

/*
 * 把格式化文本追加到缓冲区指定位置。
 * text：输出缓冲区；size：缓冲区大小；pos：当前写入位置地址；
 * format：printf 风格格式；...：格式参数。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int append_text(char *text, size_t size, size_t *pos,
                       const char *format, ...)
{
    va_list args;
    int written;

    if (*pos >= size) {
        return 0;
    }
    va_start(args, format);
    written = vsnprintf(text + *pos, size - *pos, format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= size - *pos) {
        return 0;
    }
    *pos += (size_t)written;
    return 1;
}

/*
 * 从一行文本中解析最多 max_count 个空格分隔的浮点数。
 * line：输入文本；values：输出数组；max_count：最大数值个数。
 * 返回值：解析成功返回数值个数（无数字返回 0），含非数字残留返回 -1。
 */
static int parse_section_numbers(const char *line, double *values,
                                 int max_count)
{
    const char *cursor = line;
    int count = 0;

    while (*cursor != '\0') {
        char *end = NULL;
        double value;

        while (*cursor != '\0' && isspace((unsigned char)*cursor)) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        if (count >= max_count) {
            return -1;
        }
        value = strtod(cursor, &end);
        if (end == cursor) {
            return -1;
        }
        values[count++] = value;
        cursor = end;
    }
    return count;
}

/*
 * 解析 .dat 文件中的全部 *SECTION PRINT 统计块。
 * path：.dat 文件路径；blocks：输出块数组；max_blocks：数组容量。
 * 返回值：成功返回块数量，块不完整或文件读取/格式错误返回 -1。
 */
static int parse_section_blocks(const char *path, SectionPrintBlock *blocks,
                                int max_blocks)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int count = 0;
    int field = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        const char *marker = strstr(line, " statistics for surface set ");
        if (marker != NULL) {
            const char *start = marker + strlen(" statistics for surface set ");
            const char *time_marker = strstr(start, " and time ");
            size_t length;

            if (time_marker == NULL || count >= max_blocks) {
                fclose(file);
                return -1;
            }
            length = (size_t)(time_marker - start);
            if (length >= sizeof(blocks[0].surface)) {
                fclose(file);
                return -1;
            }
            memset(&blocks[count], 0, sizeof(blocks[0]));
            memcpy(blocks[count].surface, start, length);
            blocks[count].surface[length] = '\0';
            blocks[count].time =
                strtod(time_marker + strlen(" and time "), NULL);
            ++count;
            field = 0;
            continue;
        }
        if (count == 0) {
            continue;
        }
        if (strstr(line, "total surface force") != NULL) {
            field = 1;
            continue;
        }
        if (strstr(line, "center of gravity and mean normal") != NULL) {
            field = 2;
            continue;
        }
        if (strstr(line, "moment about the center of gravity") != NULL) {
            field = 3;
            continue;
        }
        if (strstr(line, "area, normal force") != NULL) {
            field = 4;
            continue;
        }
        if (field == 0) {
            continue;
        }
        {
            double values[6];
            int number_count = parse_section_numbers(line, values, 6);

            if (number_count == 0) {
                continue;
            }
            if (field == 1 && number_count == 6) {
                blocks[count - 1].force[0] = values[0];
                blocks[count - 1].force[1] = values[1];
                blocks[count - 1].force[2] = values[2];
                blocks[count - 1].moment_origin[0] = values[3];
                blocks[count - 1].moment_origin[1] = values[4];
                blocks[count - 1].moment_origin[2] = values[5];
                blocks[count - 1].field_mask |= SECTION_BLOCK_FORCE;
                field = 0;
            } else if (field == 2 && number_count == 6) {
                blocks[count - 1].center[0] = values[0];
                blocks[count - 1].center[1] = values[1];
                blocks[count - 1].center[2] = values[2];
                blocks[count - 1].normal[0] = values[3];
                blocks[count - 1].normal[1] = values[4];
                blocks[count - 1].normal[2] = values[5];
                blocks[count - 1].field_mask |= SECTION_BLOCK_CENTER;
                field = 0;
            } else if (field == 3 && number_count == 3) {
                blocks[count - 1].moment_center[0] = values[0];
                blocks[count - 1].moment_center[1] = values[1];
                blocks[count - 1].moment_center[2] = values[2];
                blocks[count - 1].field_mask |= SECTION_BLOCK_MOMENT;
                field = 0;
            } else if (field == 4 && number_count == 5) {
                blocks[count - 1].area = values[0];
                blocks[count - 1].normal_force = values[1];
                blocks[count - 1].shear_force = values[2];
                blocks[count - 1].torque = values[3];
                blocks[count - 1].bending_moment = values[4];
                blocks[count - 1].field_mask |= SECTION_BLOCK_SUMMARY;
                field = 0;
            } else {
                fclose(file);
                return -1;
            }
        }
    }
    fclose(file);
    if (count == 0 || field != 0) {
        return -1;
    }
    {
        int i;
        for (i = 0; i < count; ++i) {
            if (blocks[i].field_mask !=
                (SECTION_BLOCK_FORCE | SECTION_BLOCK_CENTER |
                 SECTION_BLOCK_MOMENT | SECTION_BLOCK_SUMMARY)) {
                return -1;
            }
        }
    }
    return count;
}

/*
 * 判断文件是否包含指定子串。
 * path：文件路径；needle：待查找文本。
 * 返回值：包含返回 1，否则返回 0。
 */
static int section_file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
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
 * 解析、求解、写出结果并读取 .dat 中截面统计块。
 * case_name：输入和输出基础名（不含扩展名）；input：完整输入文本；
 * blocks：输出块数组；block_count：输出块数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回解析/求解/输出/读取错误码。
 */
static int run_section_print_case(const char *case_name, const char *input,
                                  SectionPrintBlock *blocks,
                                  int *block_count, CcxError *error)
{
    char input_name[128];
    char base[1024];
    char dat_path[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    int status;

    snprintf(input_name, sizeof(input_name), "%s.inp", case_name);
    ccx_error_init(error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case(input_name, input, &model, &spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(&model, &spec, &result, error);
    }
    if (status == CCX_OK) {
        snprintf(base, sizeof(base), "%s/%s", g_solid_workdir, case_name);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          error);
    }
    if (status == CCX_OK) {
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        *block_count = parse_section_blocks(dat_path, blocks, 8);
        if (*block_count < 0) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "解析 .dat 截面统计块失败");
            status = error->code;
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status;
}

/*
 * 检查两个数是否在绝对容差内接近。
 * left、right：待比较数；tolerance：绝对容差。
 * 返回值：接近返回 1，否则返回 0。
 */
static int section_close(double left, double right, double tolerance)
{
    return fabs(left - right) <= tolerance;
}

/*
 * 检查解析得到的截面统计块各分量是否与期望值一致。
 * block：解析块；surface：期望表面名；area、force、moment_origin、center、
 * normal、normal_force、shear_force、bending_moment：期望值；
 * tolerance：绝对容差。
 * 返回值：无；通过 SOLID_CHECK 记录逐项检查。
 */
static void check_section_values(const SectionPrintBlock *block,
                                 const char *surface, double area,
                                 const double force[3],
                                 const double moment_origin[3],
                                 const double center[3],
                                 const double normal[3],
                                 double normal_force, double shear_force,
                                 double torque, double bending_moment,
                                 double tolerance)
{
    int i;

    SOLID_CHECK(strcmp(block->surface, surface) == 0,
                "截面统计块表面名应匹配请求表面");
    SOLID_CHECK(section_close(block->time, 1.0, 1.0e-8),
                "截面统计块时间应为分析步时间 1");
    SOLID_CHECK(section_close(block->area, area, tolerance),
                "截面统计面积应与解析值一致");
    for (i = 0; i < 3; ++i) {
        SOLID_CHECK(section_close(block->force[i], force[i], tolerance),
                    "截面总力分量应与解析值一致");
        SOLID_CHECK(section_close(block->moment_origin[i],
                                  moment_origin[i], tolerance),
                    "截面对原点力矩分量应与解析值一致");
        SOLID_CHECK(section_close(block->center[i], center[i], tolerance),
                    "截面重心应与解析值一致");
        SOLID_CHECK(section_close(block->normal[i], normal[i], tolerance),
                    "截面平均法向应与解析值一致");
        SOLID_CHECK(section_close(block->moment_center[i], 0.0, tolerance),
                    "均匀应力时绕重心力矩应为零");
    }
    SOLID_CHECK(section_close(block->normal_force, normal_force, tolerance),
                "截面法向力应与解析值一致");
    SOLID_CHECK(section_close(block->shear_force, shear_force, tolerance),
                "截面剪力大小应与解析值一致");
    SOLID_CHECK(section_close(block->torque, torque, tolerance),
                "截面扭矩应与解析值一致");
    SOLID_CHECK(section_close(block->bending_moment, bending_moment,
                              tolerance),
                "截面弯矩大小应与解析值一致");
}

/*
 * 构造单个三维实体单元在给定仿射位移场下的 *SECTION PRINT 静力输入。
 * text：输出缓冲区；size：缓冲区大小；type_name：单元类型名；
 * coords：节点坐标表；node_count：节点数量；face_label：截面表面面标签；
 * label：*SECTION PRINT 数据行标签；ux、uy、uz：位移函数系数
 * （u_x=ux*x，u_y=uy*y，u_z=uz*z）；with_node_output：是否同时请求
 * *NODE PRINT U 与 *NODE FILE U；nonlinear_rigid：非零表示在 NLGEOM 步中
 * 给全部节点施加 x 方向 0.5 的刚性平移；step_tag：附加测试标识。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_single_solid_section_input(
    char *text, size_t size, const char *type_name,
    const double coords[][3], int node_count, const char *face_label,
    const char *label, double ux, double uy, double uz,
    int with_node_output, int nonlinear_rigid)
{
    size_t pos = 0;
    int i;

    if (!append_text(text, size, &pos, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_text(text, size, &pos, "%d,%.17g,%.17g,%.17g\n",
                         i + 1, coords[i][0], coords[i][1], coords[i][2])) {
            return 0;
        }
    }
    if (!append_text(text, size, &pos,
                     "*ELEMENT,TYPE=%s,ELSET=EALL\n1", type_name)) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_text(text, size, &pos, ",%d", i + 1)) {
            return 0;
        }
    }
    if (!append_text(text, size, &pos,
                     "\n*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                     "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
                     "*SURFACE,NAME=SEC\nEALL,%s\n", face_label)) {
        return 0;
    }
    if (!append_text(text, size, &pos,
                     "*STEP%s\n*STATIC\n*BOUNDARY\n",
                     nonlinear_rigid ? ",NLGEOM" : "")) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        double vx;
        double vy;
        double vz;

        if (nonlinear_rigid) {
            vx = 0.5;
            vy = 0.0;
            vz = 0.0;
        } else {
            vx = ux * coords[i][0];
            vy = uy * coords[i][1];
            vz = uz * coords[i][2];
        }
        if (!append_text(text, size, &pos,
                         "%d,1,1,%.17g\n%d,2,2,%.17g\n%d,3,3,%.17g\n",
                         i + 1, vx, i + 1, vy, i + 1, vz)) {
            return 0;
        }
    }
    if (with_node_output) {
        if (!append_text(text, size, &pos,
                         "*NODE PRINT,NSET=NALL\nU\n*NODE FILE\nU\n")) {
            return 0;
        }
    }
    if (!append_text(text, size, &pos,
                     "*SECTION PRINT,SURFACE=SEC,NAME=SP\n%s\n"
                     "*END STEP\n", label)) {
        return 0;
    }
    return 1;
}

/*
 * 检查全部八种三维实体单元的 *SECTION PRINT 截面统计：对完全约束的
 * 单轴应力仿射位移场，验证面形函数、法向、面积、重心、合力、力矩和
 * 各分解统计量与解析值一致。
 */
void test_section_print_solid_types(void)
{
    static const struct {
        const char *name;
        CcxElementType type;
        const double *coords;
        int node_count;
        const char *face_label;
        double face_area;
        double center_z;
        double normal_z;
    } types[] = {
        {"C3D4", CCX_ELEMENT_C3D4, &tet_unit_coords[0][0], 4, "S1",
         0.5, 0.0, -1.0},
        {"C3D10", CCX_ELEMENT_C3D10, &tet_unit_coords[0][0], 10, "S1",
         0.5, 0.0, -1.0},
        {"C3D6", CCX_ELEMENT_C3D6, &wedge6_coords[0][0], 6, "S1",
         0.5, 0.0, -1.0},
        {"C3D15", CCX_ELEMENT_C3D15, &wedge15_coords[0][0], 15, "S1",
         0.5, 0.0, -1.0},
        {"C3D8", CCX_ELEMENT_C3D8, &hex_unit_coords[0][0], 8, "S2",
         1.0, 1.0, 1.0},
        {"C3D8R", CCX_ELEMENT_C3D8R, &hex_unit_coords[0][0], 8, "S2",
         1.0, 1.0, 1.0},
        {"C3D20", CCX_ELEMENT_C3D20, &hex_unit_coords[0][0], 20, "S2",
         1.0, 1.0, 1.0},
        {"C3D20R", CCX_ELEMENT_C3D20R, &hex_unit_coords[0][0], 20, "S2",
         1.0, 1.0, 1.0}
    };
    const double sigma = 100.0;
    const double young = 1000.0;
    const double poisson = 0.3;
    double ux = -poisson * sigma / young;
    double uy = -poisson * sigma / young;
    double uz = sigma / young;
    size_t index;

    for (index = 0; index < sizeof(types) / sizeof(types[0]); ++index) {
        char text[16384];
        char case_name[64];
        SectionPrintBlock blocks[2];
        int block_count = 0;
        CcxError error;
        double force[3];
        double moment_origin[3];
        double center[3];
        double normal[3];
        double normal_force;
        int status;
        const double (*coords)[3] = (const double (*)[3])types[index].coords;

        if (!build_single_solid_section_input(
                text, sizeof(text), types[index].name, coords,
                types[index].node_count, types[index].face_label, "SOF,SOM",
                ux, uy, uz, 0, 0)) {
            SOLID_CHECK(0, "构造实体类型截面输入失败");
            continue;
        }
        snprintf(case_name, sizeof(case_name), "sp_type_%s",
                 types[index].name);
        status = run_section_print_case(case_name, text, blocks,
                                        &block_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_REQUIRE(block_count == 1,
                      "每种实体类型应输出一个截面统计块");
        if (types[index].face_area > 0.6) {
            force[0] = 0.0;
            force[1] = 0.0;
            force[2] = sigma * types[index].face_area *
                       types[index].normal_z;
            moment_origin[0] = 0.5 * force[2];
            moment_origin[1] = -0.5 * force[2];
            moment_origin[2] = 0.0;
            center[0] = 0.5;
            center[1] = 0.5;
            center[2] = types[index].center_z;
            normal[0] = 0.0;
            normal[1] = 0.0;
            normal[2] = types[index].normal_z;
        } else {
            force[0] = 0.0;
            force[1] = 0.0;
            force[2] = sigma * types[index].face_area *
                       types[index].normal_z;
            moment_origin[0] = (1.0 / 3.0) * force[2];
            moment_origin[1] = -(1.0 / 3.0) * force[2];
            moment_origin[2] = 0.0;
            center[0] = 1.0 / 3.0;
            center[1] = 1.0 / 3.0;
            center[2] = 0.0;
            normal[0] = 0.0;
            normal[1] = 0.0;
            normal[2] = types[index].normal_z;
        }
        normal_force = sigma * types[index].face_area;
        check_section_values(&blocks[0], "SEC", types[index].face_area,
                             force, moment_origin, center, normal,
                             normal_force, 0.0, 0.0, 0.0, 1.0e-4);
    }
}

/*
 * 构造两个不连通 C3D8 立方体（沿 y 相邻）在顶面 S2 组表面上的公共输入
 * 前缀部分：节点、单元、材料、截面和组合表面 TOPS。
 * text：输出缓冲区；size：缓冲区大小；pos：写入位置。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_two_cube_prefix(char *text, size_t size, size_t *pos)
{
    static const double nodes[16][3] = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0},
        {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0},
        {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0},
        {0.0, 1.0, 0.0}, {1.0, 1.0, 0.0}, {1.0, 2.0, 0.0},
        {0.0, 2.0, 0.0}, {0.0, 1.0, 1.0}, {1.0, 1.0, 1.0},
        {1.0, 2.0, 1.0}, {0.0, 2.0, 1.0}
    };
    int i;

    if (!append_text(text, size, pos, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i < 16; ++i) {
        if (!append_text(text, size, pos, "%d,%.17g,%.17g,%.17g\n",
                         i + 1, nodes[i][0], nodes[i][1], nodes[i][2])) {
            return 0;
        }
    }
    if (!append_text(text, size, pos,
                     "*ELEMENT,TYPE=C3D8,ELSET=E1\n"
                     "1,1,2,3,4,5,6,7,8\n"
                     "*ELEMENT,TYPE=C3D8,ELSET=E2\n"
                     "2,9,10,11,12,13,14,15,16\n"
                     "*ELSET,ELSET=EALL\n1,2\n"
                     "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                     "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
                     "*SURFACE,NAME=TOPS\nEALL,S2\n"
                     "*STEP\n*STATIC\n*BOUNDARY\n")) {
        return 0;
    }
    return 1;
}

/*
 * 检查组合截面上的弯曲/剪力/扭矩统计：两个不连通立方体分别施加不同
 * 单轴应力（验证法向力与绕重心弯矩）或不同剪应力（验证剪力与扭矩）。
 */
void test_section_print_bending_and_torque(void)
{
    const double young = 1000.0;
    const double poisson = 0.3;
    const double shear_modulus = young / (2.0 * (1.0 + poisson));
    static const double node_y[16] = {
        0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0,
        1.0, 1.0, 2.0, 2.0, 1.0, 1.0, 2.0, 2.0
    };
    static const double node_x[16] = {
        0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0,
        0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0
    };
    static const double node_z[16] = {
        0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0,
        0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0
    };
    char text[16384];
    size_t pos = 0;
    int i;
    SectionPrintBlock blocks[2];
    int block_count = 0;
    CcxError error;
    int status;
    const char *labels[3] = {"SOF", "SOM", "SOAREA"};
    int label_index;

    /* 单轴应力差：验证法向力、弯曲力矩与块输出顺序。 */
    if (!build_two_cube_prefix(text, sizeof(text), &pos)) {
        SOLID_REQUIRE(0, "构造双立方体前缀失败");
    }
    for (i = 0; i < 16; ++i) {
        double sigma = (i < 8) ? 100.0 : 300.0;
        double vx = -poisson * sigma / young * node_x[i];
        double vy = -poisson * sigma / young * node_y[i];
        double vz = sigma / young * node_z[i];

        if (!append_text(text, sizeof(text), &pos,
                         "%d,1,1,%.17g\n%d,2,2,%.17g\n%d,3,3,%.17g\n",
                         i + 1, vx, i + 1, vy, i + 1, vz)) {
            SOLID_REQUIRE(0, "构造双立方体弯曲输入失败");
        }
    }
    if (!append_text(text, sizeof(text), &pos,
                     "*SECTION PRINT,SURFACE=TOPS,NAME=BEND\nSOF,SOM\n"
                     "*END STEP\n")) {
        SOLID_REQUIRE(0, "构造双立方体弯曲步失败");
    }
    status = run_section_print_case("sp_bending", text, blocks,
                                    &block_count, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(block_count == 1, "双立方体应输出一个组合截面块");
    {
        double force[3] = {0.0, 0.0, 400.0};
        double moment_origin[3] = {500.0, -200.0, 0.0};
        double center[3] = {0.5, 1.0, 1.0};
        double normal[3] = {0.0, 0.0, 1.0};
        double moment_center[3] = {100.0, 0.0, 0.0};

        SOLID_CHECK(section_close(blocks[0].area, 2.0, 1.0e-8),
                    "组合截面面积应为 2");
        for (i = 0; i < 3; ++i) {
            SOLID_CHECK(section_close(blocks[0].force[i], force[i],
                                      1.0e-6),
                        "组合截面法向合力应为两单元应力面积和");
            SOLID_CHECK(section_close(blocks[0].moment_origin[i],
                                      moment_origin[i], 1.0e-5),
                        "组合截面对原点力矩应与分布应力解析值一致");
            SOLID_CHECK(section_close(blocks[0].center[i], center[i],
                                      1.0e-8),
                        "组合截面重心应按面积加权");
            SOLID_CHECK(section_close(blocks[0].normal[i], normal[i],
                                      1.0e-8),
                        "组合截面平均法向应为 +z");
            SOLID_CHECK(section_close(blocks[0].moment_center[i],
                                      moment_center[i], 1.0e-5),
                        "组合截面绕重心力矩应由非均匀应力产生");
        }
        SOLID_CHECK(section_close(blocks[0].normal_force, 400.0, 1.0e-6),
                    "组合截面法向力应为总轴向力");
        SOLID_CHECK(section_close(blocks[0].shear_force, 0.0, 1.0e-6),
                    "纯轴向应力组合截面剪力应为零");
        SOLID_CHECK(section_close(blocks[0].torque, 0.0, 1.0e-6),
                    "纯轴向应力组合截面扭矩应为零");
        SOLID_CHECK(section_close(blocks[0].bending_moment, 100.0,
                                  1.0e-5),
                    "组合截面弯矩大小应为绕重心力矩模");
    }

    /* 剪应力差：验证剪力、绕重心扭矩与平均法向分解。 */
    pos = 0;
    if (!build_two_cube_prefix(text, sizeof(text), &pos)) {
        SOLID_REQUIRE(0, "构造双立方体剪切前缀失败");
    }
    for (i = 0; i < 16; ++i) {
        double tau = (i < 8) ? 50.0 : 150.0;
        double vx = (tau / shear_modulus) * node_z[i];
        double vy = 0.0;
        double vz = 0.0;

        if (!append_text(text, sizeof(text), &pos,
                         "%d,1,1,%.17g\n%d,2,2,%.17g\n%d,3,3,%.17g\n",
                         i + 1, vx, i + 1, vy, i + 1, vz)) {
            SOLID_REQUIRE(0, "构造双立方体剪切输入失败");
        }
    }
    if (!append_text(text, sizeof(text), &pos,
                     "*SECTION PRINT,SURFACE=TOPS,NAME=TORQ\nSOF,SOM\n"
                     "*END STEP\n")) {
        SOLID_REQUIRE(0, "构造双立方体剪切步失败");
    }
    status = run_section_print_case("sp_shear_torque", text, blocks,
                                    &block_count, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(block_count == 1, "剪切组合截面应输出一个统计块");
    {
        double force[3] = {200.0, 0.0, 0.0};
        double moment_origin[3] = {0.0, 200.0, -250.0};
        double center[3] = {0.5, 1.0, 1.0};
        double normal[3] = {0.0, 0.0, 1.0};
        double moment_center[3] = {0.0, 0.0, -50.0};

        SOLID_CHECK(section_close(blocks[0].area, 2.0, 1.0e-8),
                    "剪切组合截面面积应为 2");
        for (i = 0; i < 3; ++i) {
            SOLID_CHECK(section_close(blocks[0].force[i], force[i],
                                      1.0e-6),
                        "剪切组合截面向量合力应与两单元剪应力一致");
            SOLID_CHECK(section_close(blocks[0].moment_origin[i],
                                      moment_origin[i], 1.0e-5),
                        "剪切组合截面对原点力矩应与 r×df 积分一致");
            SOLID_CHECK(section_close(blocks[0].center[i], center[i],
                                      1.0e-8),
                        "剪切组合截面重心应保持不变");
            SOLID_CHECK(section_close(blocks[0].normal[i], normal[i],
                                      1.0e-8),
                        "剪切组合截面平均法向应为 +z");
            SOLID_CHECK(section_close(blocks[0].moment_center[i],
                                      moment_center[i], 1.0e-5),
                        "剪切组合截面绕重心力矩应沿法向形成扭矩");
        }
        SOLID_CHECK(section_close(blocks[0].normal_force, 0.0, 1.0e-6),
                    "纯剪应力截面法向力应为零");
        SOLID_CHECK(section_close(blocks[0].shear_force, 200.0, 1.0e-6),
                    "纯剪应力截面剪力大小应为合剪力模");
        SOLID_CHECK(section_close(blocks[0].torque, -50.0, 1.0e-5),
                    "非均匀剪应力组合截面扭矩应与解析值一致");
        SOLID_CHECK(section_close(blocks[0].bending_moment, 0.0, 1.0e-6),
                    "绕重心力矩沿法向时弯矩大小应为零");
    }

    /* SOF、SOM、SOAREA 标签均输出同一完整统计块。 */
    for (label_index = 0; label_index < 3; ++label_index) {
        double ux = -poisson * 100.0 / young;
        double uy = -poisson * 100.0 / young;
        double uz = 100.0 / young;
        SectionPrintBlock label_block;
        int label_count = 0;
        char case_name[64];

        if (!build_single_solid_section_input(
                text, sizeof(text), "C3D8",
                (const double (*)[3])hex_unit_coords, 8, "S2",
                labels[label_index], ux, uy, uz, 0, 0)) {
            SOLID_REQUIRE(0, "构造 SOF/SOM 标签输入失败");
        }
        snprintf(case_name, sizeof(case_name), "sp_label_%d", label_index);
        status = run_section_print_case(case_name, text, &label_block,
                                        &label_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(label_count == 1 &&
                        section_close(label_block.force[2], 100.0, 1.0e-6) &&
                        section_close(label_block.area, 1.0, 1.0e-8),
                    "SOF、SOM、SOAREA 均应触发完整截面统计块");
    }
}

/*
 * 检查 *SECTION PRINT 的多个请求输出顺序、与节点打印/文件共存、SOF/SOM
 * 标题与格式、零应力结果以及 *SECTION PRINT 在非线性静力中采用当前构型
 * 坐标（刚性平移后重心随位移移动）。
 */
void test_section_print_output_and_nonlinear(void)
{
    const double young = 1000.0;
    const double poisson = 0.3;
    double ux = -poisson * 100.0 / young;
    double uy = -poisson * 100.0 / young;
    double uz = 100.0 / young;
    char text[16384];
    SectionPrintBlock blocks[4];
    int block_count = 0;
    CcxError error;
    int status;
    int i;
    char base[1024];
    char dat_path[2048];
    char frd_path[2048];

    /* 两请求顺序、与 NODE PRINT/NODE FILE 共存及格式标题。 */
    {
        size_t pos = 0;

        if (!append_text(text, sizeof(text), &pos,
                         "*NODE,NSET=NALL\n"
                         "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                         "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                         "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
                         "1,1,2,3,4,5,6,7,8\n"
                         "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                         "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
                         "*SURFACE,NAME=TOP\nEALL,S2\n"
                         "*SURFACE,NAME=BOT\nEALL,S1\n"
                         "*STEP\n*STATIC\n*BOUNDARY\n")) {
            SOLID_REQUIRE(0, "构造多请求输出输入失败");
        }
        for (i = 0; i < 8; ++i) {
            const double *coords = &hex_unit_coords[i][0];
            double vx = ux * coords[0];
            double vy = uy * coords[1];
            double vz = uz * coords[2];

            if (!append_text(text, sizeof(text), &pos,
                             "%d,1,1,%.17g\n%d,2,2,%.17g\n%d,3,3,%.17g\n",
                             i + 1, vx, i + 1, vy, i + 1, vz)) {
                SOLID_REQUIRE(0, "构造多请求输出边界失败");
            }
        }
        if (!append_text(text, sizeof(text), &pos,
                         "*NODE PRINT,NSET=NALL\nU\n*NODE FILE\nU\n"
                         "*SECTION PRINT,SURFACE=BOT,NAME=SP_BOT\nSOF\n"
                         "*SECTION PRINT,SURFACE=TOP,NAME=SP_TOP\nSOM\n"
                         "*END STEP\n")) {
            SOLID_REQUIRE(0, "构造多请求输出步失败");
        }
        status = run_section_print_case("sp_order", text, blocks,
                                        &block_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(block_count == 2, "应输出两个截面统计块");
        if (block_count == 2) {
            SOLID_CHECK(strcmp(blocks[0].surface, "BOT") == 0 &&
                            strcmp(blocks[1].surface, "TOP") == 0,
                        "截面统计块顺序应与 *SECTION PRINT 出现顺序一致");
            SOLID_CHECK(section_close(blocks[0].force[2], -100.0, 1.0e-6) &&
                            section_close(blocks[0].normal[2], -1.0,
                                          1.0e-8),
                        "底面块法向和合力方向应朝下");
            SOLID_CHECK(section_close(blocks[1].force[2], 100.0, 1.0e-6) &&
                            section_close(blocks[1].normal[2], 1.0,
                                          1.0e-8),
                        "顶面块法向和合力方向应朝上");
        }
        snprintf(base, sizeof(base), "%s/sp_order", g_solid_workdir);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        SOLID_CHECK(section_file_contains(
                        dat_path,
                        " statistics for surface set BOT and time  "
                        "0.1000000E+01"),
                    "截面块标题应包含表面名与 Fortran E14.7 时间格式");
        SOLID_CHECK(section_file_contains(
                        dat_path,
                        "   total surface force (fx,fy,fz) and moment about "
                        "the origin(mx,my,mz)"),
                    "截面块应包含总力/对原点力矩标题");
        SOLID_CHECK(section_file_contains(
                        dat_path, "   center of gravity and mean normal"),
                    "截面块应包含重心和平均法向标题");
        SOLID_CHECK(section_file_contains(
                        dat_path,
                        "   moment about the center of gravity(mx,my,mz)"),
                    "截面块应包含绕重心力矩标题");
        SOLID_CHECK(section_file_contains(
                        dat_path,
                        "   area, normal force (+ = tension), shear force "
                        "(size), torque and bending moment (size)"),
                    "截面块应包含面积/分解统计标题");
        SOLID_CHECK(section_file_contains(dat_path,
                                          "displacements (vx,vy,vz)"),
                    "*SECTION PRINT 应与节点位移打印块共存");
        SOLID_CHECK(section_file_contains(frd_path, " -4  DISP"),
                    "*SECTION PRINT 应与节点位移 FRD 输出共存");
        {
            int disp_line = 0;
            int section_line = 0;
            int line_number = 0;
            FILE *file = fopen(dat_path, "r");
            char line[1024];

            if (file != NULL) {
                while (fgets(line, sizeof(line), file) != NULL) {
                    ++line_number;
                    if (strstr(line, "displacements (vx,vy,vz)") != NULL &&
                        disp_line == 0) {
                        disp_line = line_number;
                    }
                    if (strstr(line, "statistics for surface set BOT") !=
                            NULL &&
                        section_line == 0) {
                        section_line = line_number;
                    }
                }
                fclose(file);
            }
            SOLID_CHECK(disp_line > 0 && section_line > disp_line,
                        "截面统计块应位于节点位移打印块之后");
        }
    }

    /* 零应力固定模型：统计量应为有限零值且面积/重心/法向正确。 */
    {
        static const char *const zero_input =
            "*NODE,NSET=NALL\n"
            "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
            "*SURFACE,NAME=TOP\nEALL,S2\n"
            "*BOUNDARY\nNALL,1,3\n"
            "*STEP\n*STATIC\n"
            "*SECTION PRINT,SURFACE=TOP,NAME=SPZ\nSOF,SOM\n"
            "*END STEP\n";

        status = run_section_print_case("sp_zero", zero_input, blocks,
                                        &block_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_REQUIRE(block_count == 1, "零应力模型应输出一个截面块");
        SOLID_CHECK(section_close(blocks[0].area, 1.0, 1.0e-8),
                    "零应力模型截面积应为 1");
        for (i = 0; i < 3; ++i) {
            SOLID_CHECK(section_close(blocks[0].force[i], 0.0, 1.0e-10) &&
                            section_close(blocks[0].moment_origin[i], 0.0,
                                          1.0e-10) &&
                            section_close(blocks[0].moment_center[i], 0.0,
                                          1.0e-10),
                        "零应力模型截面力和力矩应为零");
        }
        SOLID_CHECK(section_close(blocks[0].center[0], 0.5, 1.0e-8) &&
                        section_close(blocks[0].center[1], 0.5, 1.0e-8) &&
                        section_close(blocks[0].center[2], 1.0, 1.0e-8),
                    "零应力模型截面重心应为顶面中心");
        SOLID_CHECK(section_close(blocks[0].normal[2], 1.0, 1.0e-8) &&
                        section_close(blocks[0].normal_force, 0.0, 1.0e-10) &&
                        section_close(blocks[0].shear_force, 0.0, 1.0e-10) &&
                        section_close(blocks[0].torque, 0.0, 1.0e-10) &&
                        section_close(blocks[0].bending_moment, 0.0,
                                      1.0e-10),
                    "零应力模型平均法向应为 +z 且分解统计应为零");
    }

    /* NLGEOM 刚性平移：截面打印应采用参考坐标加位移的当前构型。 */
    {
        if (!build_single_solid_section_input(
                text, sizeof(text), "C3D8",
                (const double (*)[3])hex_unit_coords, 8, "S2", "SOF,SOM",
                0.0, 0.0, 0.0, 0, 1)) {
            SOLID_REQUIRE(0, "构造 NLGEOM 刚性平移输入失败");
        }
        status = run_section_print_case("sp_nlgeom_rigid", text, blocks,
                                        &block_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_REQUIRE(block_count == 1, "NLGEOM 模型应输出一个截面块");
        SOLID_CHECK(section_close(blocks[0].center[0], 1.0, 1.0e-8) &&
                        section_close(blocks[0].center[2], 1.0, 1.0e-8) &&
                        section_close(blocks[0].center[1], 0.5, 1.0e-8),
                    "NLGEOM 截面重心应计入刚性平移后的当前坐标");
        SOLID_CHECK(section_close(blocks[0].area, 1.0, 1.0e-8) &&
                        section_close(blocks[0].normal[2], 1.0, 1.0e-8),
                    "NLGEOM 刚性平移不应改变截面面积与法向");
        for (i = 0; i < 3; ++i) {
            SOLID_CHECK(section_close(blocks[0].force[i], 0.0, 1.0e-8),
                        "NLGEOM 刚性平移截面合力应为零");
        }
    }
}

/*
 * 检查 *SECTION PRINT 输出错误边界：缺少节点应力结果、几何退化表面均
 * 明确报错且不写出不完整结果。
 */
void test_section_print_errors(void)
{
    const double young = 1000.0;
    const double poisson = 0.3;
    double ux = -poisson * 100.0 / young;
    double uy = -poisson * 100.0 / young;
    double uz = 100.0 / young;
    char text[16384];
    char base[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    if (!build_single_solid_section_input(
            text, sizeof(text), "C3D8",
            (const double (*)[3])hex_unit_coords, 8, "S2", "SOF,SOM",
            ux, uy, uz, 0, 0)) {
        SOLID_REQUIRE(0, "构造截面错误测试输入失败");
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("sp_missing_stress.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    free(result.nodal_stress);
    result.nodal_stress = NULL;
    snprintf(base, sizeof(base), "%s/sp_missing_stress", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "节点平均应力") != NULL,
                "缺少节点应力结果时 *SECTION PRINT 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 退化面：把已定义表面的面节点全部改为同一节点，输出应报退化。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("sp_degenerate.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int surface_index = ccx_model_find_surface(&model, "SEC");

        SOLID_REQUIRE(surface_index != CCX_INDEX_NONE &&
                          model.surfaces[surface_index].face_count > 0,
                      "测试模型应包含 SEC 表面和面记录");
        {
            CcxSurfaceFace *face =
                &model.surfaces[surface_index].faces[0];
            int k;

            for (k = 0; k < face->node_count; ++k) {
                face->node_indices[k] = 0;
            }
        }
    }
    snprintf(base, sizeof(base), "%s/sp_degenerate", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "退化") != NULL,
                "退化截面面应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
