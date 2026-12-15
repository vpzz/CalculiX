#include "test_structures_common.h"

/* 当前测试累计检查数和失败数。 */
int g_struct_checks = 0;

int g_struct_failures = 0;

const char *g_struct_workdir = ".";

/* 标准楔形单元、壳单元节点坐标表。 */
const double wedge6_coords[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}
};

const double wedge15_coords[15][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0},
    {0.5, 0.0, 1.0}, {0.5, 0.5, 1.0}, {0.0, 0.5, 1.0},
    {0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}, {0.0, 1.0, 0.5}
};

const double tri_unit_coords[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0}
};

const double quad_unit_coords[8][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {1.0, 0.5, 0.0}, {0.5, 1.0, 0.0}, {0.0, 0.5, 0.0}
};

/*
 * 在测试工作目录写出输入文本并解析为模型和分析请求。
 * name：测试文件名；text：输入文本；model：输出模型；spec：输出分析请求；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_structure_case(const char *name, const char *text,
                                CcxModel *model, CcxAnalysisSpec *spec,
                                CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_struct_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    if (fputs(text, file) == EOF || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 初始化并运行一个完整输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int run_structure_case(const char *name, const char *text,
                              CcxModel *model, CcxAnalysisSpec *spec,
                              CcxStaticResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_structure_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 初始化一个各向同性线弹性测试材料。
 * material：输出材料；young：弹性模量；poisson：泊松比。
 */
void init_test_material(CcxMaterial *material, double young,
                               double poisson)
{
    memset(material, 0, sizeof(*material));
    material->young = young;
    material->poisson = poisson;
    material->elastic_defined = 1;
}

/*
 * 向文本缓冲区追加格式化内容。
 * buffer：目标缓冲区；size：缓冲区大小；used：已用长度地址；format：格式串；
 * 后续参数：格式参数。返回值：成功返回 1，空间不足返回 0。
 */
int struct_append(char *buffer, size_t size, size_t *used,
                         const char *format, ...)
{
    va_list args;
    int written;

    if (*used >= size) {
        return 0;
    }
    va_start(args, format);
    written = vsnprintf(buffer + *used, size - *used, format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= size - *used) {
        return 0;
    }
    *used += (size_t)written;
    return 1;
}

/*
 * 生成沿 x 方向厚度线性变化的 S4 壳条带输入前缀。
 * buffer、size、used：输出文本缓冲区及其大小和已用长度；elements：沿 x 的
 * 单元数；length、width：条带长度和宽度；t0、t1：两端节点厚度；nominal：
 * 截面名义厚度；offset：壳截面偏移分数；use_nodal：非零表示使用
 * *NODAL THICKNESS；young、poisson：弹性常数；density：正数时写入 *DENSITY；
 * expansion：正数时写入 *EXPANSION。
 * 节点编号为每截面 1 底、2 顶；返回成功 1，空间不足返回 0。
 */
int build_shell_strip_offset(char *buffer, size_t size, size_t *used,
                                    int elements, double length, double width,
                                    double t0, double t1, double nominal,
                                    double offset, int use_nodal, double young,
                                    double poisson, double density,
                                    double expansion)
{
    int i;

    if (!struct_append(buffer, size, used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i <= elements; ++i) {
        double x = length * (double)i / (double)elements;
        if (!struct_append(buffer, size, used,
                           "%d,%.17g,0,0\n%d,%.17g,%.17g,0\n",
                           2 * i + 1, x, 2 * i + 2, x, width)) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, used,
                       "*ELEMENT,TYPE=S4,ELSET=EALL\n")) {
        return 0;
    }
    for (i = 0; i < elements; ++i) {
        if (!struct_append(buffer, size, used, "%d,%d,%d,%d,%d\n", i + 1,
                           2 * i + 1, 2 * i + 3, 2 * i + 4, 2 * i + 2)) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, used,
                       "*NSET,NSET=LEFT\n1,2\n*NSET,NSET=RIGHT\n%d,%d\n"
                       "*MATERIAL,NAME=EL\n*ELASTIC\n%.17g,%.17g\n",
                       2 * elements + 1, 2 * elements + 2, young, poisson)) {
        return 0;
    }
    if (density > 0.0 &&
        !struct_append(buffer, size, used, "*DENSITY\n%.17g\n", density)) {
        return 0;
    }
    if (expansion > 0.0 &&
        !struct_append(buffer, size, used, "*EXPANSION\n%.17g\n",
                       expansion)) {
        return 0;
    }
    if (use_nodal) {
        if (!struct_append(buffer, size, used,
                           "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,"
                           "OFFSET=%.17g,NODAL THICKNESS\n%.17g\n"
                           "*NODAL THICKNESS\n", offset, nominal)) {
            return 0;
        }
        for (i = 0; i <= elements; ++i) {
            double x = length * (double)i / (double)elements;
            double thickness = t0 + (t1 - t0) * x / length;
            if (!struct_append(buffer, size, used, "%d,%.17g\n",
                               2 * i + 1, thickness) ||
                !struct_append(buffer, size, used, "%d,%.17g\n",
                               2 * i + 2, thickness)) {
                return 0;
            }
        }
    } else if (!struct_append(buffer, size, used,
                              "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,"
                              "OFFSET=%.17g\n%.17g\n", offset, nominal)) {
        return 0;
    }
    return 1;
}

/*
 * 生成零偏移的沿 x 方向变厚度 S4 壳条带输入前缀，参数含义与
 * build_shell_strip_offset 相同但省略偏移参数。
 */
int build_shell_strip(char *buffer, size_t size, size_t *used,
                             int elements, double length, double width,
                             double t0, double t1, double nominal,
                             int use_nodal, double young, double poisson,
                             double density, double expansion)
{
    return build_shell_strip_offset(buffer, size, used, elements, length,
                                    width, t0, t1, nominal, 0.0, use_nodal,
                                    young, poisson, density, expansion);
}

/*
 * 返回两个同长度数组的最大绝对差。
 * first、second：数组；count：元素数量。返回值：最大绝对差。
 */
double max_array_difference(const double *first, const double *second,
                                   int count)
{
    double maximum = 0.0;
    int i;

    for (i = 0; i < count; ++i) {
        double difference = fabs(first[i] - second[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 计算给定壳几何和材料在位移向量下的应变能 0.5*u^T*K*u。
 * geometry、material：壳几何和材料；displacement：自由度位移；
 * energy：输出应变能；error：错误对象。返回值：成功返回 CCX_OK。
 */
int shell_quadratic_energy(const CcxShellGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double *displacement, double *energy,
                                  CcxError *error)
{
    int dof_count = geometry->node_count * 6;
    double *stiffness = (double *)calloc(
        (size_t)dof_count * (size_t)dof_count, sizeof(*stiffness));
    double value = 0.0;
    int status;
    int i;
    int j;

    if (stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配壳测试刚度失败");
        return error->code;
    }
    status = ccx_shell_stiffness(geometry, material, stiffness, error);
    if (status != CCX_OK) {
        free(stiffness);
        return status;
    }
    for (i = 0; i < dof_count; ++i) {
        double product = 0.0;
        for (j = 0; j < dof_count; ++j) {
            product += stiffness[i * dof_count + j] * displacement[j];
        }
        value += 0.5 * displacement[i] * product;
    }
    free(stiffness);
    *energy = value;
    return CCX_OK;
}

/*
 * 形成壳参考面整体自由度到中面整体自由度的线性变换矩阵 G。
 * geometry：壳几何；G：输出 6*node_count 阶扁平矩阵。
 * G 为单位矩阵并在每节点平移行、转角列加入偏移耦合块 B，
 * 满足中面平移 = 参考面平移 + B*参考面转角。
 */
void shell_offset_global_transform(const CcxShellGeometry *geometry,
                                          double *G)
{
    int n = geometry->node_count * 6;
    double e = geometry->offset * geometry->thickness;
    int node;
    int row;
    int col;
    int i;

    memset(G, 0, (size_t)n * (size_t)n * sizeof(*G));
    for (i = 0; i < n; ++i) {
        G[i * n + i] = 1.0;
    }
    for (node = 0; node < geometry->node_count; ++node) {
        int base = node * 6;
        for (row = 0; row < 3; ++row) {
            for (col = 0; col < 3; ++col) {
                double value =
                    e * (geometry->axes[0][row] *
                             geometry->axes[1][col] -
                         geometry->axes[1][row] *
                             geometry->axes[0][col]);
                G[(base + row) * n + base + 3 + col] = value;
            }
        }
    }
}

/*
 * 计算矩阵相似变换 G^T*A*G。
 * G、A：n 阶扁平矩阵；out：输出 n 阶扁平矩阵；n：阶数。
 */
void shell_offset_similarity(const double *G, const double *A,
                                    double *out, int n)
{
    double *middle = (double *)calloc((size_t)n * (size_t)n,
                                      sizeof(*middle));
    int i;
    int j;
    int k;

    if (middle == NULL) {
        memset(out, 0, (size_t)n * (size_t)n * sizeof(*out));
        return;
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            double value = 0.0;
            for (k = 0; k < n; ++k) {
                value += A[i * n + k] * G[k * n + j];
            }
            middle[i * n + j] = value;
        }
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            double value = 0.0;
            for (k = 0; k < n; ++k) {
                value += G[k * n + i] * middle[k * n + j];
            }
            out[i * n + j] = value;
        }
    }
    free(middle);
}

/*
 * 计算变换向量 G^T*v。
 * G：n 阶扁平矩阵；v：长度 n 向量；out：输出长度 n 向量；n：阶数。
 */
void shell_offset_transpose_vector(const double *G, const double *v,
                                          double *out, int n)
{
    int i;
    int j;

    for (i = 0; i < n; ++i) {
        double value = 0.0;
        for (j = 0; j < n; ++j) {
            value += G[j * n + i] * v[j];
        }
        out[i] = value;
    }
}

/*
 * 返回数组元素的最大绝对值。
 * values：数组；count：元素数量。返回值：最大绝对值，空数组返回 0。
 */
double shell_offset_max_abs(const double *values, int count)
{
    double maximum = 0.0;
    int i;

    for (i = 0; i < count; ++i) {
        if (fabs(values[i]) > maximum) {
            maximum = fabs(values[i]);
        }
    }
    return maximum;
}

/*
 * 计算二次型 v^T*A*v。
 * A：n 阶扁平矩阵；v：长度 n 向量；n：阶数。返回值：二次型数值。
 */
double shell_offset_quadratic(const double *A, const double *v, int n)
{
    double value = 0.0;
    int i;
    int j;

    for (i = 0; i < n; ++i) {
        double product = 0.0;
        for (j = 0; j < n; ++j) {
            product += A[i * n + j] * v[j];
        }
        value += v[i] * product;
    }
    return value;
}

/*
 * 生成带指定壳截面偏移的 S4 条带输入前缀。
 * buffer、size、used：输出文本缓冲区及其大小和已用长度；elements：沿 x 的
 * 单元数；length、width：条带长度和宽度；thickness：壳厚度；offset：壳截面
 * 偏移比例；young、poisson：弹性常数；density：正数时写入 *DENSITY；
 * expansion：正数时写入 *EXPANSION。
 * 节点编号为每截面 1 底、2 顶；返回成功 1，空间不足返回 0。
 */
int build_shell_offset_strip(char *buffer, size_t size, size_t *used,
                                    int elements, double length, double width,
                                    double thickness, double offset,
                                    double young, double poisson,
                                    double density, double expansion)
{
    int i;

    if (!struct_append(buffer, size, used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i <= elements; ++i) {
        double x = length * (double)i / (double)elements;
        if (!struct_append(buffer, size, used,
                           "%d,%.17g,0,0\n%d,%.17g,%.17g,0\n",
                           2 * i + 1, x, 2 * i + 2, x, width)) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, used,
                       "*ELEMENT,TYPE=S4,ELSET=EALL\n")) {
        return 0;
    }
    for (i = 0; i < elements; ++i) {
        if (!struct_append(buffer, size, used, "%d,%d,%d,%d,%d\n", i + 1,
                           2 * i + 1, 2 * i + 3, 2 * i + 4, 2 * i + 2)) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, used,
                       "*NSET,NSET=LEFT\n1,2\n*NSET,NSET=RIGHT\n%d,%d\n"
                       "*MATERIAL,NAME=EL\n*ELASTIC\n%.17g,%.17g\n",
                       2 * elements + 1, 2 * elements + 2, young, poisson)) {
        return 0;
    }
    if (density > 0.0 &&
        !struct_append(buffer, size, used, "*DENSITY\n%.17g\n", density)) {
        return 0;
    }
    if (expansion > 0.0 &&
        !struct_append(buffer, size, used, "*EXPANSION\n%.17g\n",
                       expansion)) {
        return 0;
    }
    if (!struct_append(buffer, size, used,
                       "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=%.17g\n"
                       "%.17g\n",
                       offset, thickness)) {
        return 0;
    }
    return 1;
}

/*
 * 构造梁截面重心偏移在整体自由度下的线性变换矩阵 G，使整体重心自由度
 * q_c = G*q_ref。
 * geometry：梁几何；section：含 OFFSET1/OFFSET2 的梁截面；G：输出
 * 6*node_count 阶整体矩阵。
 */
int beam_offset_global_transform(const CcxBeamGeometry *geometry,
                                        const CcxSection *section, double *G,
                                        CcxError *error)
{
    double r1 = 0.0;
    double r2 = 0.0;
    double r[3];
    int n = geometry->node_count * 6;
    int node;
    int k;
    int i;
    int status;

    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }

    for (k = 0; k < 3; ++k) {
        r[k] = r1 * geometry->axes[1][k] + r2 * geometry->axes[2][k];
    }
    memset(G, 0, (size_t)n * (size_t)n * sizeof(*G));
    for (i = 0; i < n; ++i) {
        G[i * n + i] = 1.0;
    }
    for (node = 0; node < geometry->node_count; ++node) {
        int base = node * 6;
        G[(base + 0) * n + base + 3 + 1] = r[2];
        G[(base + 0) * n + base + 3 + 2] = -r[1];
        G[(base + 1) * n + base + 3 + 0] = -r[2];
        G[(base + 1) * n + base + 3 + 2] = r[0];
        G[(base + 2) * n + base + 3 + 0] = r[1];
        G[(base + 2) * n + base + 3 + 1] = -r[0];
    }
    return CCX_OK;
}

/*
 * 计算三维向量叉乘 a×b。
 * a、b：输入向量；out：输出叉乘向量。
 */
void beam_offset_cross(const double a[3], const double b[3],
                              double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 计算整体节点载荷向量的合力与关于整体原点的合力矩。
 * coords：节点整体坐标；node_count：节点数；global_load：长度 6*node_count
 * 的整体节点载荷（每节点平移 3 分量后接转动 3 分量）；force、moment：输出
 * 合力与合力矩。
 */
void beam_offset_resultants(double coords[][3], int node_count,
                                   const double *global_load, double force[3],
                                   double moment[3])
{
    int node;
    int k;

    for (k = 0; k < 3; ++k) {
        force[k] = 0.0;
        moment[k] = 0.0;
    }
    for (node = 0; node < node_count; ++node) {
        double f[3];
        double m[3];
        double cross[3];

        for (k = 0; k < 3; ++k) {
            f[k] = global_load[node * 6 + k];
            m[k] = global_load[node * 6 + 3 + k];
        }
        beam_offset_cross(coords[node], f, cross);
        for (k = 0; k < 3; ++k) {
            force[k] += f[k];
            moment[k] += cross[k] + m[k];
        }
    }
}

/*
 * 构造 B31 或 B32 梁偏心轴载、横向分布载荷与热膨胀输入。
 * buffer：输出文本；size：缓冲区大小；b32：非零表示 B32，否则 B31；
 * offset1、offset2：梁截面偏移比例；extra：追加到截面前的分析步文本。
 * 返回值：成功返回 1，空间不足返回 0。
 */
int build_beam_offset_case(char *buffer, size_t size, int b32,
                                  double offset1, double offset2,
                                  const char *extra)
{
    size_t used = 0;

    if (b32) {
        if (!struct_append(buffer, size, &used,
                           "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n"
                           "3,0,0,1\n"
                           "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n")) {
            return 0;
        }
    } else {
        if (!struct_append(buffer, size, &used,
                           "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
                           "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n")) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, &used,
                       "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                       "*DENSITY\n2.\n*EXPANSION\n1.e-5\n"
                       "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,"
                       "OFFSET1=%.17g,OFFSET2=%.17g\n"
                       "0.1,0.05\n1.,0.,0.\n%s",
                       offset1, offset2, extra)) {
        return 0;
    }
    return 1;
}

/*
 * 构造 PIPE 或 BOX 截面 B31 悬臂梁测试输入前缀，含指定 OFFSET1/OFFSET2、
 * 密度、热膨胀系数和追加文本。
 * buffer、size：输出缓冲区及大小；box：非零表示 BOX，否则 PIPE；offset1、
 * offset2：梁截面偏移比例；extra：追加在截面定义后的文本。
 * 返回值：成功返回 1，空间不足返回 0。
 */
int build_beam_pipe_box_offset_case(char *buffer, size_t size, int box,
                                           double offset1, double offset2,
                                           const char *extra)
{
    size_t used = 0;

    if (!struct_append(buffer, size, &used,
                       "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
                       "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
                       "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                       "*DENSITY\n2.\n*EXPANSION\n1.e-5\n")) {
        return 0;
    }
    if (!box) {
        if (!struct_append(buffer, size, &used,
                           "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,"
                           "SECTION=PIPE,OFFSET1=%.17g,OFFSET2=%.17g\n"
                           "0.05,0.01\n1.,0.,0.\n%s",
                           offset1, offset2, extra)) {
            return 0;
        }
    } else if (!struct_append(buffer, size, &used,
                              "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,"
                              "SECTION=BOX,OFFSET1=%.17g,OFFSET2=%.17g\n"
                              "0.1,0.08,0.01,0.012,0.009,0.011\n"
                              "1.,0.,0.\n%s",
                              offset1, offset2, extra)) {
        return 0;
    }
    return 1;
}

/*
 * 组装刚性体立方体测试输入。
 * buffer、size：输出缓冲区及大小；material_extra：*ELASTIC 之后的材料属性行；
 * pre_rigid：*SOLID SECTION 之后的附加关键字；rigid_lines：*RIGID BODY 行；
 * step_header：*STEP 及分析类型和载荷行；step_body：分析步结束行。
 * 返回值：成功返回 1，空间不足返回 0。
 */
int build_rigid_cube(char *buffer, size_t size,
                            const char *material_extra,
                            const char *pre_rigid,
                            const char *rigid_lines,
                            const char *step_header,
                            const char *step_body)
{
    size_t used = 0;

    return struct_append(
        buffer, size, &used,
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0.5,0.5,1\n10,0,0,0\n11,0.5,0.5,0\n12,2,2,2\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=TOP\n5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n%s"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n%s%s%s%s",
        material_extra, pre_rigid, rigid_lines, step_header, step_body);
}

/*
 * 解析预期失败的输入并检查错误码或错误消息片段。
 * name：临时输入文件名；text：输入文本；expected_code：期望错误码，0 表示只要求
 * 失败；needle：期望出现在错误消息中的片段，NULL 表示不检查。
 * 返回值：解析失败且满足错误码和消息条件返回 1，否则返回 0。
 */
int rigid_parse_expect_error(const char *name, const char *text,
                                    int expected_code, const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int matched;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case(name, text, &model, &spec, &error);
    matched = (status != CCX_OK);
    if (matched && expected_code != 0 && status != expected_code) {
        matched = 0;
    }
    if (matched && needle != NULL && strstr(error.message, needle) == NULL) {
        matched = 0;
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return matched;
}

/*
 * 在多点约束方程中查找指定节点、自由度和系数的项。
 * equation：方程；node：节点数组索引；dof：整体自由度；coefficient：期望系数。
 * 返回值：找到且系数在容差内返回 1，否则返回 0。
 */
int rigid_equation_has_term(const CcxMpcEquation *equation,
                                   ccx_int node, int dof, double coefficient)
{
    int i;

    for (i = 0; i < equation->term_count; ++i) {
        if (equation->terms[i].node_index == node &&
            equation->terms[i].dof == dof &&
            fabs(equation->terms[i].coefficient - coefficient) < 1.0e-12) {
            return 1;
        }
    }
    return 0;
}

/*
 * 计算全部刚性体方程在给定整体位移向量下的最大残差绝对值。
 * model：模型；disp：长度 6*node_count 的整体位移向量。
 * 返回值：所有方程残差绝对值的最大值。
 */
double rigid_equation_residual(const CcxModel *model,
                                      const double *disp)
{
    double maximum = 0.0;
    size_t i;
    int t;

    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        double residual = 0.0;
        for (t = 0; t < equation->term_count; ++t) {
            const CcxMpcTerm *term = &equation->terms[t];
            residual += term->coefficient *
                        disp[term->node_index * 6 + term->dof - 1];
        }
        if (fabs(residual) > maximum) {
            maximum = fabs(residual);
        }
    }
    return maximum;
}

/*
 * 在多点约束方程中查找以指定节点、自由度为首项（依赖自由度）的方程。
 * model：模型；node：节点数组索引；dof：整体自由度编号 1 到 6。
 * 返回值：找到返回方程指针，找不到返回 NULL。
 */
const CcxMpcEquation *rigid_equation_for_dof(const CcxModel *model,
                                                    ccx_int node, int dof)
{
    size_t i;

    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        if (equation->term_count > 0 &&
            equation->terms[0].node_index == node &&
            equation->terms[0].dof == dof) {
            return equation;
        }
    }
    return NULL;
}

/*
 * 检查结果中全部单元的积分点应力和应变是否均为零。
 * result：静力结果。
 * 返回值：全部为零返回 1，否则返回 0。
 */
int rigid_result_zero_stress(const CcxModel *model,
                                  const CcxStaticResult *result)
{
    ccx_int e;
    int ip;
    int c;

    if (result->element_stress == NULL || result->element_strain == NULL ||
        result->element_ip_offset == NULL ||
        result->element_ip_count == NULL) {
        return 1;
    }
    for (e = 0; e < model->element_count; ++e) {
        ccx_int offset = result->element_ip_offset[e];
        int count = result->element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            for (c = 0; c < 6; ++c) {
                double stress = result->element_stress[(offset + ip) * 6 + c];
                double strain = result->element_strain[(offset + ip) * 6 + c];
                if (fabs(stress) > 1.0e-10 || fabs(strain) > 1.0e-10) {
                    return 0;
                }
            }
        }
    }
    return 1;
}

/*
 * 组装两根竖向桁架连接刚性体的解析测试输入。
 * buffer、size：输出缓冲区及大小；material_extra：*ELASTIC 之后材料属性行；
 * pre_rigid：*BOUNDARY 之后和 *RIGID BODY 之前的关键字；post_rigid：
 * *RIGID BODY 之后的关键字；step_keyword：*STATIC 之后的分析步关键字；
 * load_lines：载荷行。返回值：成功返回 1，空间不足返回 0。
 */
int build_two_bar_rigid(char *buffer, size_t size,
                               const char *material_extra,
                               const char *pre_rigid,
                               const char *post_rigid,
                               const char *step_keyword,
                               const char *load_lines)
{
    size_t used = 0;

    return struct_append(
        buffer, size, &used,
        "*NODE\n"
        "1,0,0,0\n2,2,0,0\n3,0,0,1\n4,2,0,1\n5,1,0,1\n"
        "6,10,20,30\n7,0,0,0.5\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,3\n2,2,4\n"
        "*NSET,NSET=RIGID\n3,4\n*NSET,NSET=ALLN\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n%s"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,2\n6,1,1\n6,3,3\n%s"
        "*RIGID BODY,NSET=RIGID,REF NODE=5,ROT NODE=6\n%s"
        "*STEP\n*STATIC\n%s%s*END STEP\n",
        material_extra, pre_rigid, post_rigid, step_keyword, load_lines);
}

/*
 * 比较两个静力结果在指定节点范围内的位移、转角和单元应力最大绝对差。
 * 依赖自由度上的反力/反力矩属于 MPC 投影后的内部量，不与直接模型逐项比较，
 * 固支节点反力由各算例单独检查。
 * a、b：待比较结果；node_count：比较前 node_count 个节点；element_count：
 * 比较前 element_count 个单元积分点，0 表示不比较单元应力。
 * 返回值：最大绝对差。
 */
double kinematic_result_max_difference(const CcxStaticResult *a,
                                              const CcxStaticResult *b,
                                              ccx_int node_count,
                                              ccx_int element_count)
{
    double maximum = 0.0;
    ccx_int i;
    ccx_int e;

    for (i = 0; i < node_count * 3; ++i) {
        double difference;

        difference = fabs(a->displacements[i] - b->displacements[i]);
        if (difference > maximum) {
            maximum = difference;
        }
        difference = fabs(a->rotations[i] - b->rotations[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    for (e = 0; e < element_count; ++e) {
        ccx_int offset = a->element_ip_offset[e];
        ccx_int offset_b = b->element_ip_offset[e];
        int ip;

        for (ip = 0; ip < a->element_ip_count[e]; ++ip) {
            int component;

            for (component = 0; component < 6; ++component) {
                double difference =
                    fabs(a->element_stress[(offset + ip) * 6 + component] -
                         b->element_stress[(offset_b + ip) * 6 + component]);
                if (difference > maximum) {
                    maximum = difference;
                }
            }
        }
    }
    return maximum;
}
