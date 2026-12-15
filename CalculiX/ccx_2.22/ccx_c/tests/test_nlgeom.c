#include "analysis.h"
#include "input.h"
#include "model.h"
#include "output.h"
#include "../src/analysis/nlgeom_internal.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 当前测试累计检查数和失败数。 */
static int g_nl_checks = 0;
static int g_nl_failures = 0;
static const char *g_nl_workdir = ".";

static int parse_nl_case(const char *name, const char *text, CcxModel *model,
                         CcxAnalysisSpec *spec, CcxError *error);

#define NL_REQUIRE(condition, message)                                       \
    do {                                                                      \
        ++g_nl_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_nl_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)

#define NL_CHECK(condition, message)                                         \
    do {                                                                      \
        ++g_nl_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_nl_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/*
 * 向文本缓冲区追加格式化内容。
 * buffer：目标缓冲区；size：缓冲区大小；used：已用长度地址；format：格式串；
 * 后续参数：格式参数。返回值：成功返回 1，空间不足或格式错误返回 0。
 */
static int append_format(char *buffer, size_t size, size_t *used,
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
 * 判断文本文件是否包含指定子串。
 * path：文件路径；needle：目标子串。返回值：包含返回 1，否则返回 0。
 */
static int file_contains(const char *path, const char *needle)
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
 * 计算两个等长数组中对应元素的最大绝对差。
 * left、right：待比较数组；count：元素数量。
 * 返回值：最大绝对差。
 */
static double array_max_abs_difference(const double *left,
                                       const double *right, size_t count)
{
    double maximum = 0.0;
    size_t i;

    for (i = 0; i < count; ++i) {
        double difference = fabs(left[i] - right[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 计算数组中元素绝对值的最大值。
 * values：数组；count：元素数量。
 * 返回值：最大绝对值。
 */
static double array_max_abs_value(const double *values, size_t count)
{
    double maximum = 0.0;
    size_t i;

    for (i = 0; i < count; ++i) {
        double value = fabs(values[i]);
        if (value > maximum) {
            maximum = value;
        }
    }
    return maximum;
}

/*
 * 把文本中第一次出现的子串替换为另一子串并复制到目标缓冲区。
 * dest：目标缓冲区；size：目标缓冲区字节数；source：源文本；from：待替换子串；
 * to：替换后的子串。返回值：成功返回 1，未找到子串或缓冲区不足返回 0。
 */
static int replace_substring_copy(char *dest, size_t size, const char *source,
                                  const char *from, const char *to)
{
    const char *match = strstr(source, from);
    size_t prefix;
    size_t from_length;
    size_t to_length;
    size_t suffix_length;

    if (match == NULL) {
        return 0;
    }
    prefix = (size_t)(match - source);
    from_length = strlen(from);
    to_length = strlen(to);
    suffix_length = strlen(match + from_length);
    if (prefix + to_length + suffix_length + 1 > size) {
        return 0;
    }
    memcpy(dest, source, prefix);
    memcpy(dest + prefix, to, to_length);
    memcpy(dest + prefix + to_length, match + from_length,
           suffix_length + 1);
    return 1;
}

/* 二维几何非线性八种完全积分单元的类型名。 */
static const char *const nl_2d_type_names[8] = {
    "CPE3", "CPE4", "CPE6", "CPE8", "CAX3", "CAX4", "CAX6", "CAX8"
};

/* 二维几何非线性八种完全积分单元的单单元网格文本。 */
static const char *const nl_2d_meshes[8] = {
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,0,1\n"
    "*ELEMENT,TYPE=CPE3,ELSET=E\n1,1,2,3\n",
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
    "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n",
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,0,1\n4,0.5,0\n5,0.5,0.5\n6,0,0.5\n"
    "*ELEMENT,TYPE=CPE6,ELSET=E\n1,1,2,3,4,5,6\n",
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
    "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n"
    "*ELEMENT,TYPE=CPE8,ELSET=E\n1,1,2,3,4,5,6,7,8\n",
    "*NODE,NSET=NALL\n1,1,0\n2,2,0\n3,1,1\n"
    "*ELEMENT,TYPE=CAX3,ELSET=E\n1,1,2,3\n",
    "*NODE,NSET=NALL\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
    "*ELEMENT,TYPE=CAX4,ELSET=E\n1,1,2,3,4\n",
    "*NODE,NSET=NALL\n1,1,0\n2,2,0\n3,1,1\n4,1.5,0\n5,1.5,0.5\n6,1,0.5\n"
    "*ELEMENT,TYPE=CAX6,ELSET=E\n1,1,2,3,4,5,6\n",
    "*NODE,NSET=NALL\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
    "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n"
    "*ELEMENT,TYPE=CAX8,ELSET=E\n1,1,2,3,4,5,6,7,8\n"
};

/* 二维几何非线性单单元测试的零指定位移边界条件。 */
static const char *const nl_2d_boundaries[8] = {
    "1,1,2\n2,2,2\n",
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n3,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n3,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n3,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n"
};

/* 二维几何非线性单单元测试的截面厚度行（轴对称为空）。 */
static const char *const nl_2d_sections[8] = {
    "1.\n", "1.\n", "1.\n", "1.\n", "", "", "", ""
};

/* 二维几何非线性单单元测试的小集中载荷。 */
static const char *const nl_2d_loads[8] = {
    "3,2,1.0e-3\n", "3,2,1.0e-3\n", "3,2,1.0e-3\n", "3,2,1.0e-3\n",
    "2,1,1.0e-3\n", "3,1,1.0e-3\n", "5,1,1.0e-3\n", "3,1,1.0e-3\n"
};

/* 平面应力四种完全积分单元的类型名。 */
static const char *const nl_2d_cps_type_names[4] = {
    "CPS3", "CPS4", "CPS6", "CPS8"
};

/* 平面应力四种完全积分单元的单单元网格文本。 */
static const char *const nl_2d_cps_meshes[4] = {
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,0,1\n"
    "*ELEMENT,TYPE=CPS3,ELSET=E\n1,1,2,3\n",
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
    "*ELEMENT,TYPE=CPS4,ELSET=E\n1,1,2,3,4\n",
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,0,1\n4,0.5,0\n5,0.5,0.5\n6,0,0.5\n"
    "*ELEMENT,TYPE=CPS6,ELSET=E\n1,1,2,3,4,5,6\n",
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
    "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n"
    "*ELEMENT,TYPE=CPS8,ELSET=E\n1,1,2,3,4,5,6,7,8\n"
};

/* 二维几何非线性四种减缩积分单元的类型名。 */
static const char *const nl_2d_reduced_type_names[4] = {
    "CPS4R", "CPE4R", "CAX4R", "CAX8R"
};

/* 二维几何非线性四种减缩积分单元的单单元网格文本。 */
static const char *const nl_2d_reduced_meshes[4] = {
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
    "*ELEMENT,TYPE=CPS4R,ELSET=E\n1,1,2,3,4\n",
    "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
    "*ELEMENT,TYPE=CPE4R,ELSET=E\n1,1,2,3,4\n",
    "*NODE,NSET=NALL\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
    "*ELEMENT,TYPE=CAX4R,ELSET=E\n1,1,2,3,4\n",
    "*NODE,NSET=NALL\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
    "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n"
    "*ELEMENT,TYPE=CAX8R,ELSET=E\n1,1,2,3,4,5,6,7,8\n"
};

/* 二维几何非线性四种减缩积分单元的单单元指定位移边界。 */
static const char *const nl_2d_reduced_boundaries[4] = {
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n"
};

/* 二维几何非线性四种减缩积分单元的单单元截面厚度行（轴对称为空）。 */
static const char *const nl_2d_reduced_sections[4] = {
    "1.\n", "1.\n", "", ""
};

/* 二维几何非线性四种减缩积分单元的小集中载荷。 */
static const char *const nl_2d_reduced_loads[4] = {
    "3,2,1.0e-3\n", "3,2,1.0e-3\n", "3,1,1.0e-3\n", "3,1,1.0e-3\n"
};

/* 平面应变 CPE4 2x2 块体网格，节点按行优先编号，含常用边界与顶边集合。 */
static const char *const nl_2d_block_mesh_text =
    "*NODE,NSET=NALL\n"
    "1,0,0\n2,1,0\n3,2,0\n"
    "4,0,1\n5,1,1\n6,2,1\n"
    "7,0,2\n8,1,2\n9,2,2\n"
    "*ELEMENT,TYPE=CPE4,ELSET=E\n"
    "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
    "*ELSET,ELSET=TOPEL\n3,4\n"
    "*NSET,NSET=LEFT\n1,4,7\n"
    "*NSET,NSET=RIGHT\n3,6,9\n"
    "*NSET,NSET=BOT\n1,2,3\n"
    "*NSET,NSET=TOP\n7,8,9\n";

/* 平面应力 CPS4 2x2 块体网格，节点与集合布局同平面应变块体。 */
static const char *const nl_2d_cps_block_mesh_text =
    "*NODE,NSET=NALL\n"
    "1,0,0\n2,1,0\n3,2,0\n"
    "4,0,1\n5,1,1\n6,2,1\n"
    "7,0,2\n8,1,2\n9,2,2\n"
    "*ELEMENT,TYPE=CPS4,ELSET=E\n"
    "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
    "*ELSET,ELSET=TOPEL\n3,4\n"
    "*NSET,NSET=LEFT\n1,4,7\n"
    "*NSET,NSET=RIGHT\n3,6,9\n"
    "*NSET,NSET=BOT\n1,2,3\n"
    "*NSET,NSET=TOP\n7,8,9\n";

/*
 * 独立计算三维可压缩 Neo-Hooke 模型的第二 Piola-Kirchhoff 应力和 Cauchy 应力。
 * c10：Neo-Hooke 参数 C10；d1：体积参数 D1；
 * deformation：3x3 变形梯度 F，行 i 列 j 表示 dx_i/dX_j；
 * second_piola：输出六分量第二 Piola-Kirchhoff 应力；
 * cauchy：输出六分量 Cauchy 应力。
 * 无返回值；按 U=C10*(I1_bar-3)+(J-1)^2/D1 解析公式
 * S=2*C10*J^(-2/3)*I - (2/3)*C10*J^(-2/3)*I1*C^(-1)
 *   + 2*J*(J-1)/D1*C^(-1)，sigma=F*S*F^T/J 计算，供二维超弹性解析
 * 和厚度伸长参考解使用，不调用被测实现。
 */
static void nl_test_neohooke_reference(const double c10, const double d1,
                                       const double deformation[3][3],
                                       double second_piola[6],
                                       double cauchy[6])
{
    double c[3][3];
    double inverse[3][3];
    double s[3][3];
    double sigma[3][3];
    double det_c;
    double jacobian;
    double i1;
    double jm23;
    double a;
    double volume;
    double value;
    int i;
    int j;
    int k;
    int l;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            value = 0.0;
            for (k = 0; k < 3; ++k) {
                value += deformation[k][i] * deformation[k][j];
            }
            c[i][j] = value;
        }
    }
    det_c = nl_mat3_det(c);
    jacobian = sqrt(det_c);
    inverse[0][0] = (c[1][1] * c[2][2] - c[1][2] * c[2][1]) / det_c;
    inverse[0][1] = (c[0][2] * c[2][1] - c[0][1] * c[2][2]) / det_c;
    inverse[0][2] = (c[0][1] * c[1][2] - c[0][2] * c[1][1]) / det_c;
    inverse[1][0] = inverse[0][1];
    inverse[1][1] = (c[0][0] * c[2][2] - c[0][2] * c[2][0]) / det_c;
    inverse[1][2] = (c[0][2] * c[1][0] - c[0][0] * c[1][2]) / det_c;
    inverse[2][0] = inverse[0][2];
    inverse[2][1] = inverse[1][2];
    inverse[2][2] = (c[0][0] * c[1][1] - c[0][1] * c[1][0]) / det_c;
    i1 = c[0][0] + c[1][1] + c[2][2];
    jm23 = pow(jacobian, -2.0 / 3.0);
    a = 2.0 * c10 * jm23;
    volume = -(2.0 / 3.0) * c10 * jm23 * i1 +
             2.0 * jacobian * (jacobian - 1.0) / d1;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            s[i][j] = a * ((i == j) ? 1.0 : 0.0) + volume * inverse[i][j];
        }
    }
    second_piola[0] = s[0][0];
    second_piola[1] = s[1][1];
    second_piola[2] = s[2][2];
    second_piola[3] = s[0][1];
    second_piola[4] = s[0][2];
    second_piola[5] = s[1][2];
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            value = 0.0;
            for (k = 0; k < 3; ++k) {
                for (l = 0; l < 3; ++l) {
                    value += deformation[i][k] * s[k][l] *
                             deformation[j][l];
                }
            }
            sigma[i][j] = value / jacobian;
        }
    }
    cauchy[0] = sigma[0][0];
    cauchy[1] = sigma[1][1];
    cauchy[2] = sigma[2][2];
    cauchy[3] = sigma[0][1];
    cauchy[4] = sigma[0][2];
    cauchy[5] = sigma[1][2];
}

/*
 * 用独立解析公式求 Neo-Hooke 平面应变或平面应力单轴拉伸的横向伸长。
 * c10、d1：Neo-Hooke 参数；lambda_y：轴向伸长；
 * plane_strain：非零表示平面应变（Fzz=1），零表示平面应力（Fzz=横向伸长）；
 * 返回值：满足 Sxx=0 的横向正伸长。
 * 对 Sxx(lambda_x) 在 [1e-4,10] 内用二分法求根，不调用被测求解器。
 */
static double nl_test_neohooke_lateral_stretch(double c10, double d1,
                                               double lambda_y,
                                               int plane_strain)
{
    double low = 1.0e-4;
    double high = 10.0;
    double mid;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    int iteration;

    for (iteration = 0; iteration < 120; ++iteration) {
        mid = 0.5 * (low + high);
        memset(deformation, 0, sizeof(deformation));
        deformation[0][0] = mid;
        deformation[1][1] = lambda_y;
        deformation[2][2] = plane_strain ? 1.0 : mid;
        nl_test_neohooke_reference(c10, d1,
                                   (const double (*)[3])deformation,
                                   second_piola, cauchy);
        if (second_piola[0] > 0.0) {
            high = mid;
        } else {
            low = mid;
        }
    }
    return 0.5 * (low + high);
}

/*
 * 解析包含单个二维超弹性单元的测试输入并建立单元缓存。
 * name：测试输入文件名；mesh：单单元网格文本；section：*SOLID SECTION 数据行；
 * hyper_text：材料非线性文本；model、spec、cache：输出模型、分析请求和缓存；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 * 分析步固定为 *STEP,NLGEOM 和空 *STATIC，用于直接调用内部单元接口。
 */
static int nl_test_parse_hyper_element(const char *name, const char *mesh,
                                       const char *section,
                                       const char *hyper_text,
                                       CcxModel *model, CcxAnalysisSpec *spec,
                                       CcxNlElementCache *cache,
                                       CcxError *error)
{
    char text[8192];
    size_t used = 0;
    int status;

    if (!append_format(text, sizeof(text), &used, "%s", mesh) ||
        !append_format(text, sizeof(text), &used,
                       "*MATERIAL,NAME=M\n%s"
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                       "*BOUNDARY\n1,2,2\n"
                       "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                       hyper_text, section)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "构造二维超弹性单元输入失败");
        return error->code;
    }
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_error_init(error);
    status = parse_nl_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    status = nl_build_element_cache(model, 0, cache, error);
    if (status == CCX_OK) {
        cache->small_strain = 0;
        cache->symmetrize_tangent = 0;
    }
    return status;
}

/*
 * 阶段37二维超弹性测试覆盖的可压缩超弹性材料文本。
 * 依次覆盖 Neo-Hooke、Mooney-Rivlin、Yeoh、Arruda-Boyce、Ogden N=1/2/3、
 * 多项式 N=1/2/3 和减缩多项式 N=1/2/3，全部采用正的 D 参数。
 */
static const char *const nl_hyperelastic_material_texts[14] = {
    "*HYPERELASTIC,NEO HOOKE\n50.,0.001\n",
    "*HYPERELASTIC,MOONEY-RIVLIN\n30.,20.,0.002\n",
    "*HYPERELASTIC,YEOH\n50.,10.,5.,0.001,0.002,0.003\n",
    "*HYPERELASTIC,ARRUDA-BOYCE\n100.,1000.,0.001\n",
    "*HYPERELASTIC,OGDEN,N=1\n3.4,2.1,0.001\n",
    "*HYPERELASTIC,OGDEN,N=2\n3.4,2.1,0.5,3.0,0.001,0.002\n",
    "*HYPERELASTIC,OGDEN,N=3\n"
    "3.4,2.1,0.5,3.0,0.2,4.0,0.001,0.002\n0.003\n",
    "*HYPERELASTIC,POLYNOMIAL,N=1\n30.,20.,0.001\n",
    "*HYPERELASTIC,POLYNOMIAL,N=2\n"
    "30.,20.,1.,1.,1.,0.001,0.002\n",
    "*HYPERELASTIC,POLYNOMIAL,N=3\n"
    "30.,20.,0.,0.,0.,0.,0.,0.,0.,0.001,0.002,0.003\n",
    "*HYPERELASTIC,REDUCED POLYNOMIAL,N=1\n30.,0.001\n",
    "*HYPERELASTIC,REDUCED POLYNOMIAL,N=2\n30.,1.,0.001,0.002\n",
    "*HYPERELASTIC,REDUCED POLYNOMIAL,N=3\n"
    "30.,1.,0.1,0.001,0.002,0.003\n",
    "*HYPERFOAM,N=2\n"
    "4.0,2.0,1.0,2.0,0.2,0.1\n"
};

/*
 * 由超弹性材料在单位变形处的切线提取小应变等效线弹性模量和泊松比。
 * material：含超弹性定义的材料；young、poisson：输出等效 E 和 nu；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，切线或推导的弹性常数无效返回相应错误码。
 * 在 F=I 处调用超弹性应力切线，取 D[xx][yy] 为 Lamé 常数 lambda、
 * D[xy][xy] 为剪切模量 mu，再由 E=mu(3*lambda+2*mu)/(lambda+mu)、
 * nu=lambda/(2*(lambda+mu)) 换算；该换算只用于二维小载荷线弹性对照。
 */
static int nl_test_hyperelastic_moduli(const CcxMaterial *material,
                                       double *young, double *poisson,
                                       CcxError *error)
{
    double deformation[3][3] = {
        {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}
    };
    double stress[6];
    double tangent[36];
    double lambda;
    double shear;
    double denominator;
    int status;

    status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                          tangent, error);
    if (status != CCX_OK) {
        return status;
    }
    lambda = tangent[0 * 6 + 1];
    shear = tangent[3 * 6 + 3];
    denominator = lambda + shear;
    if (!(shear > 0.0) || !isfinite(shear) || !(denominator > 0.0) ||
        !isfinite(denominator) || !isfinite(lambda)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "超弹性小应变等效弹性常数无效：%s", material->name);
        return error->code;
    }
    *young = shear * (3.0 * lambda + 2.0 * shear) / denominator;
    *poisson = lambda / (2.0 * denominator);
    if (!(*young > 0.0) || !isfinite(*young) || !isfinite(*poisson)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "超弹性小应变等效模量无效：%s", material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 在测试工作目录写出输入文本并解析为模型和分析请求。
 * name：测试文件名；text：输入文本；model：输出模型；spec：输出分析请求；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_nl_case(const char *name, const char *text, CcxModel *model,
                         CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_nl_workdir, name);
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
 * 初始化并运行一个完整几何非线性输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_nl_case(const char *name, const char *text, CcxModel *model,
                       CcxAnalysisSpec *spec, CcxStaticResult *result,
                       CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_nl_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 构造二维几何非线性输入文本，按需替换网格中的单元类型名。
 * buffer、size：输出缓冲区及字节数；mesh_text：网格文本；replace_from、
 * replace_to：非空时把网格文本中第一个 replace_from 替换为 replace_to；
 * material_text：材料文本；section_text：截面文本；boundary_text：*BOUNDARY
 * 数据行；model_extra：写在 *STEP 之前的附加文本（如振幅）；step_keyword：
 * *STEP 附加选项（如 ",NLGEOM"）；static_text：*STATIC 行及其数据行；
 * step_extra：分析步内附加文本（如步内边界）；load_text：载荷文本；
 * print_text：打印和文件输出文本。
 * 返回值：成功返回 1，替换失败或缓冲区不足返回 0。
 */
static int build_2d_nl_case_text(char *buffer, size_t size,
                                 const char *mesh_text,
                                 const char *replace_from,
                                 const char *replace_to,
                                 const char *material_text,
                                 const char *section_text,
                                 const char *boundary_text,
                                 const char *model_extra,
                                 const char *step_keyword,
                                 const char *static_text,
                                 const char *step_extra,
                                 const char *load_text,
                                 const char *print_text)
{
    char mesh[4096];
    size_t used = 0;
    int written;

    if (replace_from != NULL) {
        if (!replace_substring_copy(mesh, sizeof(mesh), mesh_text,
                                    replace_from, replace_to)) {
            return 0;
        }
    } else {
        written = snprintf(mesh, sizeof(mesh), "%s", mesh_text);
        if (written < 0 || (size_t)written >= sizeof(mesh)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used, "%s", mesh)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", material_text)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", section_text)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*BOUNDARY\n%s",
                       boundary_text)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", model_extra)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*STEP%s\n%s", step_keyword,
                       static_text)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", step_extra)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", load_text)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s*END STEP\n",
                       print_text)) {
        return 0;
    }
    return 1;
}

/*
 * 测试二维减缩单元在 NLGEOM 大变形路径上的零位移切线应等于线性静力刚度。
 * name：测试输入文件名；mesh：单单元网格文本；section：截面厚度行文本；
 * hyper_material：待检验的超弹性材料定义文本。
 * 无返回值；结果直接累计到测试计数。该检查同时确认单点减缩单元的参考构型
 * 沙漏刚度与线性静力 ccx_solid_stiffness 使用的 K_hg 完全一致，并确认
 * CAX8R 的 2x2 减缩积分不含额外沙漏项。
 */
static void check_2d_reduced_zero_tangent(const char *name, const char *mesh,
                                          const char *section)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double u_zero[CCX_MAX_ELEMENT_DOFS];
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double k_linear[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double k_nonlinear[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double max_linear = 0.0;
    double max_difference = 0.0;
    int dof_count;
    int status;
    int i;
    int j;

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             mesh, section);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case(name, text, &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    dof_count = cache.local_dof_count;
    NL_REQUIRE((size_t)dof_count <= CCX_MAX_ELEMENT_DOFS,
               "二维减缩单元自由度数超限");
    memset(u_zero, 0, sizeof(u_zero));
    status = ccx_solid_stiffness(&cache.solid, cache.material, k_linear,
                                 &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_solid_internal(&cache, u_zero, f_local, k_nonlinear,
                               NULL, NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                               &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            size_t index = (size_t)i * (size_t)dof_count + (size_t)j;
            double difference = fabs(k_nonlinear[index] - k_linear[index]);

            if (fabs(k_linear[index]) > max_linear) {
                max_linear = fabs(k_linear[index]);
            }
            if (difference > max_difference) {
                max_difference = difference;
            }
        }
    }
    NL_CHECK(max_linear > 0.0, "二维减缩线性刚度应为非零");
    NL_CHECK(max_difference <= 1.0e-10 * fmax(1.0, max_linear),
             "零位移处非线性切线与线性静力刚度（含沙漏）应一致");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查二维单点减缩单元非线性路径的沙漏稳定项。
 * name：测试输入文件名；mesh：单单元网格文本；section：截面厚度行文本；
 * axisymmetric：轴对称单元传 1，否则传 0。
 * 无返回值；结果直接累计到测试计数。检查沙漏刚度对称非零、对刚体平移与
 * 常应变线性场零作用、对纯沙漏模态产生正稳定能并与非线性内力一致，
 * 轴对称单元还检查径向沙漏能量大于轴向（含环向 u_r/r 贡献）。
 */
static void check_2d_reduced_hourglass_force(const char *name,
                                             const char *mesh,
                                             const char *section,
                                             int axisymmetric)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double hourglass[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double displacement[CCX_MAX_ELEMENT_DOFS];
    double product[CCX_MAX_ELEMENT_DOFS];
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double energy_radial;
    double energy_axial;
    double max_entry = 0.0;
    double max_residual = 0.0;
    double max_force = 0.0;
    double max_force_difference = 0.0;
    int dof_count;
    int status;
    int i;
    int j;
    int node;

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             mesh, section);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case(name, text, &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    dof_count = cache.local_dof_count;
    NL_REQUIRE(dof_count == 8, "二维单点减缩单元自由度数应为 8");
    status = ccx_solid_hourglass_stiffness(&cache.solid, cache.material,
                                           hourglass, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value =
                hourglass[(size_t)i * (size_t)dof_count + (size_t)j];

            if (fabs(value) > max_entry) {
                max_entry = fabs(value);
            }
            if (fabs(value - hourglass[(size_t)j * (size_t)dof_count +
                                       (size_t)i]) > max_residual) {
                max_residual =
                    fabs(value - hourglass[(size_t)j * (size_t)dof_count +
                                           (size_t)i]);
            }
        }
    }
    NL_CHECK(max_entry > 1.0e-8, "二维减缩非线性沙漏刚度应为非零");
    NL_CHECK(max_residual <= 1.0e-12 * max_entry,
             "二维减缩非线性沙漏刚度应保持对称");
    /* 刚体平移。 */
    for (i = 0; i < dof_count; ++i) {
        displacement[i] = 1.0;
    }
    max_residual = 0.0;
    for (i = 0; i < dof_count; ++i) {
        product[i] = 0.0;
        for (j = 0; j < dof_count; ++j) {
            product[i] +=
                hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                displacement[j];
        }
        max_residual = fmax(max_residual, fabs(product[i]));
    }
    NL_CHECK(max_residual <= 1.0e-10 * max_entry,
             "沙漏刚度不应对刚体平移产生节点力");
    /* 常应变线性位移场。 */
    for (node = 0; node < cache.node_count; ++node) {
        displacement[node * 2] =
            0.002 * cache.reference_coordinates[node][0] +
            0.0004 * cache.reference_coordinates[node][1];
        displacement[node * 2 + 1] =
            -0.0005 * cache.reference_coordinates[node][0] +
            0.001 * cache.reference_coordinates[node][1];
    }
    max_residual = 0.0;
    for (i = 0; i < dof_count; ++i) {
        product[i] = 0.0;
        for (j = 0; j < dof_count; ++j) {
            product[i] +=
                hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                displacement[j];
        }
        max_residual = fmax(max_residual, fabs(product[i]));
    }
    NL_CHECK(max_residual <= 1.0e-10 * max_entry,
             "沙漏刚度不应对常应变线性场产生节点力");
    /* 纯沙漏模态：径向与轴向模态稳定能。 */
    memset(displacement, 0, sizeof(displacement));
    for (node = 0; node < 4; ++node) {
        displacement[node * 2] = (node % 2 == 0) ? 1.0 : -1.0;
    }
    energy_radial = 0.0;
    for (i = 0; i < dof_count; ++i) {
        product[i] = 0.0;
        for (j = 0; j < dof_count; ++j) {
            product[i] +=
                hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                displacement[j];
        }
        energy_radial += displacement[i] * product[i];
    }
    memset(displacement, 0, sizeof(displacement));
    for (node = 0; node < 4; ++node) {
        displacement[node * 2 + 1] = (node % 2 == 0) ? 1.0 : -1.0;
    }
    energy_axial = 0.0;
    for (i = 0; i < dof_count; ++i) {
        product[i] = 0.0;
        for (j = 0; j < dof_count; ++j) {
            product[i] +=
                hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                displacement[j];
        }
        energy_axial += displacement[i] * product[i];
    }
    NL_CHECK(energy_radial > 0.0 && energy_axial > 0.0,
             "二维减缩沙漏模态应具有正稳定能量");
    if (axisymmetric) {
        NL_CHECK(energy_radial > energy_axial,
                 "CAX4R 径向沙漏能量应包含环向 u_r/r 项贡献");
    }
    /* 小振幅纯沙漏模态下非线性内力应等于 K_hg*u。 */
    for (node = 0; node < 4; ++node) {
        displacement[node * 2] =
            ((node % 2 == 0) ? 1.0e-7 : -1.0e-7);
    }
    for (i = 0; i < dof_count; ++i) {
        product[i] = 0.0;
        for (j = 0; j < dof_count; ++j) {
            product[i] +=
                hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                displacement[j];
        }
    }
    status = nl_solid_internal(&cache, displacement, f_local, NULL, NULL,
                               NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                               &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        double difference = fabs(f_local[i] - product[i]);
        max_force = fmax(max_force, fabs(product[i]));
        max_force_difference = fmax(max_force_difference, difference);
    }
    NL_CHECK(max_force > 1.0e-8, "纯沙漏模态应产生非零沙漏内力");
    NL_CHECK(max_force_difference <= 1.0e-9 * fmax(1.0, max_force),
             "非线性单点内力应等于参考构型沙漏刚度乘位移");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查二维减缩大变形单元在非均匀位移下的切线对称性与中心差分一致性。
 * name：测试输入文件名；mesh：单单元网格文本；section：截面厚度行文本；
 * u_local：单元局部节点位移；dof_count：自由度数量。
 * 无返回值；结果直接累计到测试计数。
 */
static void check_2d_reduced_tangent(const char *name, const char *mesh,
                                     const char *section,
                                     const double *u_local, int dof_count)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double k_local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double f_plus[CCX_MAX_ELEMENT_DOFS];
    double f_minus[CCX_MAX_ELEMENT_DOFS];
    double perturbed[CCX_MAX_ELEMENT_DOFS];
    double max_stiffness = 0.0;
    double step = 1.0e-7;
    int status;
    int i;
    int j;

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             mesh, section);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case(name, text, &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    cache.symmetrize_tangent = 0;
    NL_REQUIRE(cache.local_dof_count == dof_count,
               "二维减缩单元自由度数应与测试数组一致");
    status = nl_solid_internal(&cache, u_local, f_local, k_local, NULL,
                               NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                               &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            max_stiffness =
                fmax(max_stiffness,
                     fabs(k_local[(size_t)i * (size_t)dof_count +
                                  (size_t)j]));
        }
    }
    NL_CHECK(max_stiffness > 0.0, "二维减缩大变形切线应为非零");
    for (i = 0; i < dof_count; ++i) {
        for (j = i + 1; j < dof_count; ++j) {
            NL_CHECK(
                fabs(k_local[(size_t)i * (size_t)dof_count + (size_t)j] -
                     k_local[(size_t)j * (size_t)dof_count + (size_t)i]) <=
                    1.0e-8 * fmax(1.0, max_stiffness),
                "二维减缩大变形切线应保持对称");
        }
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] += step;
        status = nl_solid_internal(&cache, perturbed, f_plus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = nl_solid_internal(&cache, perturbed, f_minus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double derivative = (f_plus[i] - f_minus[i]) / (2.0 * step);
            NL_CHECK(
                fabs(derivative -
                     k_local[(size_t)i * (size_t)dof_count + (size_t)j]) <=
                    1.0e-3 * fmax(1.0, max_stiffness),
                "二维减缩大变形切线应与内力中心差分一致");
        }
    }
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造单轴型桁架测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端部集中力；static_line：*STATIC 数据行；extra：附加在分析步内的字符串；
 * use_temperature：是否附加温度载荷。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_truss_case(char *buffer, size_t size, int nlgeom, double load,
                            const char *static_line, const char *extra,
                            int use_temperature)
{
    size_t used = 0;
    if (!append_format(buffer, size, &used,
                       "*NODE\n1,0,0,0\n2,1,0,0\n"
                       "*ELEMENT,TYPE=T3D2,ELSET=E\n1,1,2\n"
                       "*NSET,NSET=NALL\n1,2\n"
                       "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n"
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                       "*BOUNDARY\n1,1,3\n2,2,3\n"
                       "*STEP%s\n*STATIC\n%s\n*CLOAD\n2,1,%.17g\n%s"
                       "",
                       nlgeom ? ",NLGEOM" : "", static_line, load,
                       extra != NULL ? extra : "")) {
        return 0;
    }
    if (use_temperature) {
        if (!append_format(buffer, size, &used,
                           "*TEMPERATURE\n2,10.\n")) {
            return 0;
        }
    }
    return append_format(buffer, size, &used,
                         "*NODE PRINT,NSET=NALL\nU\n*END STEP\n");
}

/*
 * 构造八单元 B31 悬臂梁测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端部竖向集中力。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_beam_case(char *buffer, size_t size, int nlgeom, double load)
{
    size_t used = 0;
    int i;

    if (!append_format(buffer, size, &used, "*NODE\n")) {
        return 0;
    }
    for (i = 0; i < 9; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,0,0\n", i + 1,
                           2.0 * (double)i / 8.0)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=B31,ELSET=EALL\n")) {
        return 0;
    }
    for (i = 0; i < 8; ++i) {
        if (!append_format(buffer, size, &used, "%d,%d,%d\n", i + 1, i + 1,
                           i + 2)) {
            return 0;
        }
    }
    return append_format(
        buffer, size, &used,
        "*NSET,NSET=NALL\n1,9\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.05,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n"
        "*CLOAD\n9,2,%.17g\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
        nlgeom ? ",NLGEOM" : "", load);
}

/*
 * 构造四单元 B32 悬臂梁测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端部竖向集中力。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_b32_case(char *buffer, size_t size, int nlgeom, double load)
{
    size_t used = 0;
    int i;

    if (!append_format(buffer, size, &used, "*NODE\n")) {
        return 0;
    }
    for (i = 0; i < 9; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,0,0\n", i + 1,
                           0.25 * (double)i)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=B32,ELSET=EALL\n")) {
        return 0;
    }
    for (i = 0; i < 4; ++i) {
        if (!append_format(buffer, size, &used, "%d,%d,%d,%d\n", i + 1,
                           2 * i + 1, 2 * i + 2, 2 * i + 3)) {
            return 0;
        }
    }
    return append_format(
        buffer, size, &used,
        "*NSET,NSET=NALL\n1,9\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.05,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n"
        "*CLOAD\n9,2,%.17g\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
        nlgeom ? ",NLGEOM" : "", load);
}

/*
 * 构造四单元 C3D8 悬臂实体测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端面竖向总集中力；element_type：实体单元类型名。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_solid_case(char *buffer, size_t size, int nlgeom, double load,
                            const char *element_type)
{
    size_t used = 0;
    int ix;
    int iy;
    int iz;
    int ids[5][2][2];
    int id = 0;
    int e;

    if (!append_format(buffer, size, &used, "*NODE\n")) {
        return 0;
    }
    for (ix = 0; ix <= 4; ++ix) {
        for (iy = 0; iy < 2; ++iy) {
            for (iz = 0; iz < 2; ++iz) {
                ++id;
                ids[ix][iy][iz] = id;
                if (!append_format(buffer, size, &used, "%d,%d,%d,%d\n", id,
                                   ix, iy, iz)) {
                    return 0;
                }
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=EALL\n", element_type)) {
        return 0;
    }
    for (e = 0; e < 4; ++e) {
        if (!append_format(
                buffer, size, &used, "%d,%d,%d,%d,%d,%d,%d,%d,%d\n", e + 1,
                ids[e][0][0], ids[e][1][0], ids[e][1][1], ids[e][0][1],
                ids[e + 1][0][0], ids[e + 1][1][0], ids[e + 1][1][1],
                ids[e + 1][0][1])) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*NSET,NSET=LEFT\n%d,%d,%d,%d\n"
                       "*NSET,NSET=RIGHT\n%d,%d,%d,%d\n"
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                       "*BOUNDARY\nLEFT,1,3\n"
                       "*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n*CLOAD\n",
                       ids[0][0][0], ids[0][0][1], ids[0][1][0], ids[0][1][1],
                       ids[4][0][0], ids[4][0][1], ids[4][1][0], ids[4][1][1],
                       nlgeom ? ",NLGEOM" : "")) {
        return 0;
    }
    for (iy = 0; iy < 2; ++iy) {
        for (iz = 0; iz < 2; ++iz) {
            if (!append_format(buffer, size, &used, "%d,2,%.17g\n",
                               ids[4][iy][iz], -load / 4.0)) {
                return 0;
            }
        }
    }
    return append_format(buffer, size, &used,
                         "*NODE PRINT,NSET=LEFT\nU,RF\n*END STEP\n");
}

/*
 * 构造八单元 S4 悬臂壳测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端边法向总集中力。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_shell_case(char *buffer, size_t size, int nlgeom, double load)
{
    size_t used = 0;
    int ix;
    int iy;
    int ids[5][3];
    int id = 0;
    int e = 0;
    int i;

    if (!append_format(buffer, size, &used, "*NODE\n")) {
        return 0;
    }
    for (ix = 0; ix <= 4; ++ix) {
        for (iy = 0; iy <= 2; ++iy) {
            ++id;
            ids[ix][iy] = id;
            if (!append_format(buffer, size, &used, "%d,%d,%d,0\n", id, ix,
                               iy)) {
                return 0;
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=S4,ELSET=EALL\n")) {
        return 0;
    }
    for (ix = 0; ix < 4; ++ix) {
        for (iy = 0; iy < 2; ++iy) {
            ++e;
            if (!append_format(buffer, size, &used, "%d,%d,%d,%d,%d\n", e,
                               ids[ix][iy], ids[ix + 1][iy],
                               ids[ix + 1][iy + 1], ids[ix][iy + 1])) {
                return 0;
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*NSET,NSET=LEFT\n%d,%d,%d\n"
                       "*NSET,NSET=RIGHT\n%d,%d,%d\n"
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                       "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
                       "*BOUNDARY\nLEFT,1,6\n"
                       "*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n*CLOAD\n",
                       ids[0][0], ids[0][1], ids[0][2], ids[4][0], ids[4][1],
                       ids[4][2], nlgeom ? ",NLGEOM" : "")) {
        return 0;
    }
    for (i = 0; i <= 2; ++i) {
        if (!append_format(buffer, size, &used, "%d,3,%.17g\n", ids[4][i],
                           load / 3.0)) {
            return 0;
        }
    }
    return append_format(buffer, size, &used,
                         "*NODE PRINT,NSET=LEFT\nRF\n*END STEP\n");
}

/*
 * 测试 *STEP,NLGEOM 和 *STATIC 数据行的解析与错误检查。
 */
static void test_nlgeom_parser(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5,
                                "0.2,1.,1e-6,0.5", "", 0),
               "构造解析测试桁架输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser.inp", text, &model, &spec, &error);
    NL_CHECK(status == CCX_OK, "*STEP,NLGEOM 应能正常解析");
    NL_CHECK(spec.nlgeom == 1, "解析后应标记几何非线性");
    NL_CHECK(fabs(spec.static_initial_increment - 0.2) < 1.0e-12,
             "*STATIC 初始增量应被保存");
    NL_CHECK(fabs(spec.static_time_period - 1.0) < 1.0e-12,
             "*STATIC 分析步总时间应为 1");
    NL_CHECK(fabs(spec.static_min_increment - 1.0e-6) < 1.0e-18,
             "*STATIC 最小增量应被保存");
    NL_CHECK(fabs(spec.static_max_increment - 0.5) < 1.0e-12,
             "*STATIC 最大增量应被保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "",
                                "", 0),
               "构造默认增量输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_default.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status == CCX_OK, "省略 *STATIC 数据行应使用默认增量");
    NL_CHECK(fabs(spec.static_initial_increment - 1.0) < 1.0e-12 &&
                 fabs(spec.static_max_increment - 1.0) < 1.0e-12,
             "默认初始和最大增量应为 1");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "2.0",
                                "", 0),
               "构造非法初始增量输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_bad_increment.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "增量") != NULL,
             "初始增量超过最大增量应报错");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=E\n1,1,2\n"
             "*NSET,NSET=NALL\n1,2\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.5\n"
             "*NODE PRINT,NSET=NALL\nU\n*END STEP\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_two_steps.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "第二") != NULL,
             "几何非线性后继续第二分析步应报错");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}

/*
 * 测试桁架大变形精确解、小载荷线性一致性及结果文件输出。
 */
static void test_truss_nlgeom(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double root = 1.324717957244746;
    double linear_u;
    double nonlinear_u;
    char base[1024];
    char path[1200];
    int status;

    NL_REQUIRE(build_truss_case(
                   text, sizeof(text), 1, 0.5, "0.2,1.,1e-6,0.2",
                   "*NODE FILE\nU\n", 0),
               "构造桁架大变形输入失败");
    status = run_nl_case("nl_truss_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "桁架大变形算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - (root - 1.0)) < 1.0e-7,
             "桁架大变形端部位移应等于精确解");
    NL_CHECK(fabs(result.element_axial_force[0] - 0.5) < 1.0e-7,
             "桁架大变形轴力应等于外载荷");
    NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0,
             "应返回几何非线性和满载荷状态");
    NL_CHECK(result.increment_count >= 5 && result.iteration_count > 0,
             "最大增量 0.2 时应完成多个载荷增量");
    NL_CHECK(result.max_free_residual < 1.0e-6,
             "桁架大变形最终残差应很小");
    snprintf(base, sizeof(base), "%s/nl_truss_out", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_CHECK(status == CCX_OK, "几何非线性桁架结果文件应能写出");
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements"), "DAT 应包含位移表");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, "DISP"), "FRD 应包含位移结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 0, 1.0e-6, "",
                                "", 0),
               "构造桁架线性小载荷输入失败");
    status = run_nl_case("nl_truss_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "桁架线性小载荷应求解成功");
    linear_u = result.displacements[3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 1.0e-6, "",
                                "", 0),
               "构造桁架非线性小载荷输入失败");
    status = run_nl_case("nl_truss_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "桁架非线性小载荷应求解成功");
    nonlinear_u = result.displacements[3];
    NL_CHECK(fabs(nonlinear_u - linear_u) <=
                 1.0e-5 * fmax(1.0e-12, fabs(linear_u)),
             "桁架小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 B31 梁小载荷线性一致性和大转动平衡。
 */
static void test_beam_nlgeom(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    int status;

    NL_REQUIRE(build_beam_case(text, sizeof(text), 0, 1.0e-4),
               "构造梁线性小载荷输入失败");
    status = run_nl_case("nl_beam_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "梁线性小载荷应求解成功");
    linear_tip = result.displacements[8 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_beam_case(text, sizeof(text), 1, 1.0e-4),
               "构造梁非线性小载荷输入失败");
    status = run_nl_case("nl_beam_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "梁非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[8 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "梁小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_beam_case(text, sizeof(text), 1, 50.0),
               "构造梁大变形输入失败");
    status = run_nl_case("nl_beam_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "梁大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "梁大变形应完成满载荷求解");
    NL_CHECK(result.displacements[8 * 3 + 0] < -1.0 &&
                 result.displacements[8 * 3 + 1] > 1.0,
             "梁大变形端部应产生明显水平收缩和竖向位移");
    NL_CHECK(fabs(result.reactions[0 * 3 + 1] + 50.0) < 1.0e-3,
             "梁根部竖向反力应平衡端部载荷");
    NL_CHECK(fabs(result.reaction_moments[0 * 3 + 2] +
                  50.0 * (2.0 + result.displacements[8 * 3 + 0])) < 1.0e-3,
             "梁根部弯矩应满足大变形整体力矩平衡");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "梁大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_b32_case(text, sizeof(text), 0, 1.0e-4),
               "构造 B32 线性小载荷输入失败");
    status = run_nl_case("nl_b32_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "B32 线性小载荷应求解成功");
    linear_tip = result.displacements[8 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_b32_case(text, sizeof(text), 1, 1.0e-4),
               "构造 B32 非线性小载荷输入失败");
    status = run_nl_case("nl_b32_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "B32 非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[8 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "B32 小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 C3D8 实体小载荷线性一致性和大变形收敛平衡。
 */
static void test_solid_nlgeom(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    double reaction_sum;
    int node;
    int status;

    NL_REQUIRE(build_solid_case(text, sizeof(text), 0, 1.0e-4, "C3D8"),
               "构造实体线性小载荷输入失败");
    status = run_nl_case("nl_solid_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体线性小载荷应求解成功");
    linear_tip = result.displacements[19 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 1.0e-4, "C3D8"),
               "构造实体非线性小载荷输入失败");
    status = run_nl_case("nl_solid_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[19 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "实体小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 20.0, "C3D8"),
               "构造实体大变形输入失败");
    status = run_nl_case("nl_solid_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "实体大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "实体大变形应完成满载荷求解");
    NL_CHECK(result.displacements[19 * 3 + 1] < -1.0,
             "实体大变形端部竖向位移应明显大于线性范围");
    reaction_sum = 0.0;
    for (node = 0; node < 20; ++node) {
        if (node == 0 || node == 1 || node == 2 || node == 3) {
            reaction_sum += result.reactions[node * 3 + 1];
        }
    }
    NL_CHECK(fabs(reaction_sum - 20.0) < 1.0e-3,
             "实体固定端竖向反力总和应平衡 20 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "实体大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 0, 1.0e-4, "C3D8R"),
               "构造 C3D8R 线性小载荷输入失败");
    status = run_nl_case("nl_solid_r_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 线性小载荷应求解成功");
    linear_tip = result.displacements[19 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 1.0e-4, "C3D8R"),
               "构造 C3D8R 非线性小载荷输入失败");
    status = run_nl_case("nl_solid_r_nonlinear_small.inp", text, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[19 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "C3D8R 小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 20.0, "C3D8R"),
               "构造 C3D8R 大变形输入失败");
    status = run_nl_case("nl_solid_r_large.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "C3D8R 大变形应完成满载荷求解");
    NL_CHECK(result.displacements[19 * 3 + 1] < -1.0,
             "C3D8R 大变形端部竖向位移应明显大于线性范围");
    reaction_sum = 0.0;
    for (node = 0; node < 20; ++node) {
        if (node == 0 || node == 1 || node == 2 || node == 3) {
            reaction_sum += result.reactions[node * 3 + 1];
        }
    }
    NL_CHECK(fabs(reaction_sum - 20.0) < 1.0e-3,
             "C3D8R 固定端竖向反力总和应平衡 20 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "C3D8R 大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 S4 壳小载荷线性一致性和大变形收敛平衡。
 */
static void test_shell_nlgeom(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    double reaction_sum;
    int node;
    int status;

    NL_REQUIRE(build_shell_case(text, sizeof(text), 0, 1.0e-6),
               "构造壳线性小载荷输入失败");
    status = run_nl_case("nl_shell_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "壳线性小载荷应求解成功");
    linear_tip = result.displacements[14 * 3 + 2];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_shell_case(text, sizeof(text), 1, 1.0e-6),
               "构造壳非线性小载荷输入失败");
    status = run_nl_case("nl_shell_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "壳非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[14 * 3 + 2];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "壳小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_shell_case(text, sizeof(text), 1, 0.1),
               "构造壳大变形输入失败");
    status = run_nl_case("nl_shell_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "壳大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "壳大变形应完成满载荷求解");
    NL_CHECK(result.displacements[14 * 3 + 2] > 2.0,
             "壳大变形端部法向位移应明显增大");
    reaction_sum = 0.0;
    for (node = 0; node < 3; ++node) {
        reaction_sum += result.reactions[node * 3 + 2];
    }
    NL_CHECK(fabs(reaction_sum + 0.1) < 1.0e-4,
             "壳固定边竖向反力总和应平衡 0.1 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "壳大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非零壳截面偏移与几何非线性、材料非线性增量静力路径的组合拒绝。
 */
static void test_shell_offset_nonlinear_rejection(void)
{
    static const char *const nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,3,0.01\n4,3,0.01\n"
        "*END STEP\n";
    static const char *const plastic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,0.001\n4,1,0.001\n"
        "*END STEP\n";
    static const char *const nodal_offset_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25,"
        "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\nNALL,0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,3,0.01\n4,3,0.01\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_offset_nlgeom.inp", nlgeom_input, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与壳偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_offset_plastic.inp", plastic_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "材料非线性与壳偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_offset_nodal_nlgeom.inp", nodal_offset_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与壳偏移加节点厚度组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非零梁截面偏移与几何非线性和材料非线性增量静力路径的组合拒绝。
 */
static void test_beam_offset_nonlinear_rejection(void)
{
    static const char *const nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,OFFSET1=0.2\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,2,1.\n*END STEP\n";
    static const char *const plastic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,OFFSET2=-0.3\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,0.5\n*END STEP\n";
    static const char *const pipe_nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=PIPE,OFFSET1=0.2\n"
        "0.05,0.01\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,2,1.\n*END STEP\n";
    static const char *const box_plastic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=BOX,OFFSET2=-0.1\n"
        "0.1,0.08,0.01,0.012,0.009,0.011\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,0.5\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_beam_offset_nlgeom.inp", nlgeom_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_beam_offset_plastic.inp", plastic_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "材料非线性与梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_pipe_offset_nlgeom.inp", pipe_nlgeom_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与 PIPE 梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_box_offset_plastic.inp", box_plastic_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "材料非线性与 BOX 梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 SPRINGA 有限长度大变形和 SPRING1 在 NLGEOM 下的固定方向刚度。
 */
static void test_spring_nlgeom(void)
{
    const char *springa =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*NSET,NSET=NALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,10.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    const char *spring1 =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*NSET,NSET=NALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n1\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_springa_large.inp", springa, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "SPRINGA 大变形算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - 1.0) < 1.0e-8,
             "SPRINGA 在 F/k=1 时应产生单位伸长");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring1.inp", spring1, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "SPRING1 几何非线性算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - 0.1) < 1.0e-10,
             "SPRING1 固定方向位移应为 F/k=0.1");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试几何非线性模式下应明确拒绝的模型与载荷组合。
 */
static void test_nlgeom_errors(void)
{
    const char *axisymmetric_quad =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    const char *axisymmetric_quad8 =
        "*NODE\n"
        "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,1.5,0,0\n6,2,0.5,0\n7,1.5,1,0\n8,1,0.5,0\n"
        "*ELEMENT,TYPE=CAX8R,ELSET=E\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_error_cax4r.inp", axisymmetric_quad, &model,
                         &spec, &result, &error);
    NL_CHECK(status == CCX_OK && result.is_nonlinear == 1 &&
                 result.max_free_residual < 1.0e-5,
             "减缩积分 CAX4R 几何非线性应正常求解并收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_error_cax8r.inp", axisymmetric_quad8, &model,
                         &spec, &result, &error);
    NL_CHECK(status == CCX_OK && result.is_nonlinear == 1 &&
                 result.max_free_residual < 1.0e-5,
             "减缩积分 CAX8R 几何非线性应正常求解并收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "",
                                "", 1),
               "构造缺少膨胀系数的非线性温度输入失败");
    status = run_nl_case("nl_error_temperature.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "EXPANSION") != NULL,
             "非实体非线性温度载荷缺少 *EXPANSION 时应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试几何非线性静力中的非零指定位移和 *BOUNDARY,AMPLITUDE。
 */
static void test_nlgeom_prescribed(void)
{
    const char *input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n3,1,1,0.1\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*END STEP\n";
    const char *amplitudes =
        "*AMPLITUDE,NAME=BA\n0.,0.,1.,0.5\n";
    char with_amplitude[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int written;

    status = run_nl_case("nl_presc.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.05) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.1) < 1.0e-10,
             "非零指定位移应满足对称链式桁架位移解");
    NL_CHECK(fabs(result.reactions[0] + 53.8125) < 1.0e-6 &&
                 fabs(result.reactions[6] - 53.8125) < 1.0e-6,
             "非零指定位移应产生正确的端部反力");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "非零指定位移下自由方程应平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(with_amplitude, sizeof(with_amplitude), "%s%s",
                       amplitudes, input);
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(with_amplitude),
               "构造振幅边界输入失败");
    {
        char *boundary = strstr(with_amplitude, "*BOUNDARY");
        if (boundary != NULL) {
            memmove(boundary + strlen("*BOUNDARY") + strlen(",AMPLITUDE=BA"),
                    boundary + strlen("*BOUNDARY"),
                    strlen(boundary + strlen("*BOUNDARY")) + 1);
            memcpy(boundary, "*BOUNDARY,AMPLITUDE=BA",
                   strlen("*BOUNDARY,AMPLITUDE=BA"));
        }
    }
    status = run_nl_case("nl_presc_amp.inp", with_amplitude, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.025) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.05) < 1.0e-10,
             "边界振幅应缩放非零指定位移");
    NL_CHECK(fabs(result.reactions[6] - 25.9453125) < 1.0e-6,
             "边界振幅缩放后反力应与末态位移一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造均匀受热的单 C3D8 立方体输入，static_line 为 *STATIC 行，
 * 其中 direct 为 1 时使用 *STATIC,DIRECT。
 * buffer：输出文本；size：缓冲区大小；direct：是否启用 DIRECT；
 * static_line：*STATIC 数据行。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_thermal_cube(char *buffer, size_t size, int direct,
                              const char *static_line)
{
    return snprintf(
               buffer, size,
               "*NODE,NSET=NALL\n"
               "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
               "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
               "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
               "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
               "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
               "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
               "*STEP,NLGEOM\n*STATIC%s\n%s\n"
               "*BOUNDARY\n1,1,3\n4,1,1\n5,1,1\n8,1,1\n"
               "2,2,2\n5,2,2\n6,2,2\n2,3,3\n3,3,3\n4,3,3\n"
               "*TEMPERATURE\nNALL,100.\n"
               "*NODE PRINT,NSET=NALL\nU\nRF\n*END STEP\n",
               direct ? ",DIRECT" : "", static_line) < (int)size;
}

/*
 * 测试几何非线性静力温度载荷的自由热膨胀精确解和增量历史输出。
 */
static void test_nlgeom_temperature_and_direct(void)
{
    char text[4096];
    char base[1024];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double alpha_temperature = 1.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * alpha_temperature) - 1.0;
    int status;
    int i;

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 0, ""),
               "构造非线性热膨胀输入失败");
    status = run_nl_case("nl_thermal_free.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-10 &&
                 fabs(result.displacements[6] - expected) < 1.0e-10 &&
                 fabs(result.displacements[7] - expected) < 1.0e-10 &&
                 fabs(result.displacements[14] - expected) < 1.0e-10,
             "均匀热膨胀位移应等于 Green-Lagrange 热应变精确解");
    for (i = 0; i < 8; ++i) {
        NL_CHECK(fabs(result.reactions[i * 3]) < 1.0e-6 &&
                     fabs(result.reactions[i * 3 + 1]) < 1.0e-6 &&
                     fabs(result.reactions[i * 3 + 2]) < 1.0e-6,
                 "自由热膨胀反力应接近零");
    }
    for (i = 0; i < 8 * 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i]) < 1.0e-5,
                 "自由热膨胀应力应接近零");
    }
    NL_CHECK(result.history_count >= 1,
             "非线性静力应记录收敛增量历史");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造 DIRECT 热膨胀输入失败");
    status = run_nl_case("nl_thermal_direct.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.static_direct == 1, "应解析 *STATIC,DIRECT 选项");
    NL_CHECK(result.history_count == 4, "固定增量应恰好完成四个增量");
    for (i = 0; i < result.history_count; ++i) {
        NL_CHECK(result.history_increments[i] == i + 1 &&
                     fabs(result.history_times[i] -
                          0.25 * (double)(i + 1)) < 1.0e-12 &&
                     result.history_iterations[i] >= 1 &&
                     result.history_residuals[i] < 1.0e-8,
                 "固定增量历史序号、时间和残差应正确");
    }
    snprintf(base, sizeof(base), "%s/nl_thermal_direct_out", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, "固定增量结果文件应能写出");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "2.500000E-01") &&
                 file_contains(path, "5.000000E-01") &&
                 file_contains(path, "7.500000E-01"),
             "STA 应逐增量记录时间");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "ITER") &&
                 file_contains(path, "RESID"),
             "CVG 应包含收敛摘要表头");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造带 INC 限制的 DIRECT 输入失败");
    {
        const char *old_step = "*STEP,NLGEOM\n";
        char *step = strstr(text, old_step);
        const char *new_step = "*STEP,NLGEOM,INC=2\n";
        NL_REQUIRE(step != NULL, "应能找到 NLGEOM 步行");
        memmove(step + strlen(new_step), step + strlen(old_step),
                strlen(step + strlen(old_step)) + 1);
        memcpy(step, new_step, strlen(new_step));
    }
    status = run_nl_case("nl_direct_inc_limit.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
             "非线性静力应遵守 *STEP,INC 增量上限");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造带充足 INC 上限的 DIRECT 输入失败");
    {
        const char *old_step = "*STEP,NLGEOM\n";
        char *step = strstr(text, old_step);
        const char *new_step = "*STEP,NLGEOM,INC=4\n";
        NL_REQUIRE(step != NULL, "应能找到 NLGEOM 步行");
        memmove(step + strlen(new_step), step + strlen(old_step),
                strlen(step + strlen(old_step)) + 1);
        memcpy(step, new_step, strlen(new_step));
    }
    status = run_nl_case("nl_direct_inc_ok.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status == CCX_OK && result.history_count == 4,
             "增量上限等于实际增量数时应成功完成");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造非线性静力单轴拉伸立方体输入文本。
 * buffer：输出缓冲区；size：缓冲区大小；material_block：材料定义文本；
 * element_type：单元类型名。返回值：成功返回 1，空间不足返回 0。
 */
static int build_nl_tension_cube(char *buffer, size_t size,
                                 const char *material_block,
                                 const char *element_type)
{
    return snprintf(
               buffer, size,
               "*NODE,NSET=NALL\n"
               "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
               "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
               "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
               "*NSET,NSET=X0\n1,4,5,8\n"
               "%s"
               "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
               "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
               "*BOUNDARY\nX0,1,1\n1,2,3\n4,3,3\n5,2,2\n"
               "*STEP,NLGEOM\n*STATIC\n"
               "*CLOAD\n2,1,2.5\n3,1,2.5\n6,1,2.5\n7,1,2.5\n"
               "*END STEP\n",
               element_type, material_block) < (int)size;
}

/*
 * 检查非线性静力温度相关热膨胀、初始温度处的弹性模量和减缩单元沙漏温度。
 */
static void test_nlgeom_temperature_dependent(void)
{
    static const char *const free_thermal_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*BOUNDARY\n1,1,3\n4,1,1\n5,1,1\n8,1,1\n"
        "2,2,2\n5,2,2\n6,2,2\n2,3,3\n3,3,3\n4,3,3\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const variable_material =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n";
    static const char *const constant_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n500.,0.3\n";
    char text[4096];
    CcxModel model_variable;
    CcxModel model_constant;
    CcxAnalysisSpec spec_variable;
    CcxAnalysisSpec spec_constant;
    CcxStaticResult result_variable;
    CcxStaticResult result_constant;
    CcxError error;
    double thermal_strain = 2.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * thermal_strain) - 1.0;
    double max_difference;
    int i;
    int status;

    status = run_nl_case("nl_temp_free_thermal.inp", free_thermal_input,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result_variable.displacements[3] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[6] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[7] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[14] - expected) <
                     1.0e-10,
             "非线性温度相关自由热膨胀位移错误");
    for (i = 0; i < 48; ++i) {
        NL_CHECK(fabs(result_variable.element_stress[i]) < 1.0e-5,
                 "非线性温度相关自由热膨胀应力应接近零");
    }
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);

    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), variable_material,
                                     "C3D8"),
               "构造温度相关非线性拉伸输入失败");
    status = run_nl_case("nl_temp_variable_tension.inp", text,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), constant_material,
                                     "C3D8"),
               "构造常值非线性拉伸输入失败");
    status = run_nl_case("nl_temp_constant_tension.inp", text,
                         &model_constant, &spec_constant,
                         &result_constant, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    max_difference = 0.0;
    for (i = 0; i < 8 * 3; ++i) {
        double difference = fabs(result_variable.displacements[i] -
                                 result_constant.displacements[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-10,
             "非线性初始温度处弹性模量应取 E(100)=500");
    max_difference = 0.0;
    for (i = 0; i < 8 * 6; ++i) {
        double difference = fabs(result_variable.element_stress[i] -
                                 result_constant.element_stress[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-8,
             "非线性初始温度处积分点应力应与常值 E(100) 一致");
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);
    ccx_static_result_free(&result_constant);
    ccx_analysis_spec_free(&spec_constant);
    ccx_model_free(&model_constant);

    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), variable_material,
                                     "C3D8R"),
               "构造温度相关减缩非线性拉伸输入失败");
    status = run_nl_case("nl_temp_variable_tension_r.inp", text,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), constant_material,
                                     "C3D8R"),
               "构造常值减缩非线性拉伸输入失败");
    status = run_nl_case("nl_temp_constant_tension_r.inp", text,
                         &model_constant, &spec_constant,
                         &result_constant, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    max_difference = 0.0;
    for (i = 0; i < 8 * 3; ++i) {
        double difference = fabs(result_variable.displacements[i] -
                                 result_constant.displacements[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-10,
             "C3D8R 初始温度处刚度与沙漏项应取 E(100)=500");
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);
    ccx_static_result_free(&result_constant);
    ccx_analysis_spec_free(&spec_constant);
    ccx_model_free(&model_constant);
}

/*
 * 测试几何非线性静力中的齐次多点约束消元。
 */
static void test_nlgeom_mpc(void)
{
    const char *input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*EQUATION\n2\n3,1,1.,2,1,-1.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stretch;
    int status;

    status = run_nl_case("nl_mpc.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.free_dof_count == 1,
             "多点约束消元后应只剩一个自由方程");
    NL_CHECK(fabs(result.displacements[3] - result.displacements[6]) <
                 1.0e-12,
             "多点约束应保持依赖自由度位移相等");
    stretch = 1.0 + result.displacements[3];
    NL_CHECK(fabs(500.0 * (stretch * stretch * stretch - stretch) - 1.0) <
                 1.0e-8,
             "非线性桁架与多点约束组合应满足精确平衡方程");
    NL_CHECK(fabs(result.reactions[0] + 1.0) < 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "非线性多点约束反力应平衡外载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非线性静力中的离心死载荷：小载荷与线性静力一致、振幅缩放和收敛残差。
 */
static void test_nlgeom_centrifugal(void)
{
    static const char *const linear_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const nonlinear_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const amplitude_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD,AMPLITUDE=A1\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const half_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD\n"
        "EALL,CENTRIF,0.00005,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement;
    int status;

    status = run_nl_case("centrif_linear_truss.inp", linear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_displacement = result.displacements[3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_nonlinear_truss.inp", nonlinear_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_displacement) <=
                 1.0e-4 * fabs(linear_displacement),
             "小载荷非线性离心桁架位移应与线性静力一致");
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 2,
             "非线性离心静力应执行增量求解");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "非线性离心静力自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_amplitude_truss.inp", amplitude_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] -
                  0.5 * linear_displacement) < 1.0e-10,
             "振幅末值 0.5 的非线性离心载荷应按比例缩放");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_half_truss.inp", half_input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.5 * linear_displacement) <
                 1.0e-10,
             "半幅值非线性离心载荷结果应等于振幅缩放结果");
    NL_CHECK(fabs(linear_displacement -
                  2.0 * 1.0e-4 * 8.0 / (3.0 * 1000.0)) < 1.0e-12,
             "旋转桁架端部小载荷位移解析值错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查几何非线性静力中的 *DSLOAD 表面压力：小载荷一致性、死载荷缩放和振幅。
 */
static void test_nlgeom_dsload_pressure(void)
{
    static const char *const linear_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const nonlinear_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DSLOAD\nTOP,P,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const amplitude_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,0.5\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DSLOAD,AMPLITUDE=A1\n"
        "TOP,P,0.01\n*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement;
    double reaction_sum;
    int i;
    int status;

    status = run_nl_case("dsload_linear_cube.inp", linear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_displacement = result.displacements[4 * 3 + 2];
    NL_CHECK(fabs(linear_displacement + 0.00001) < 1.0e-12,
             "线性静力 DSLOAD 压力顶面位移应为 -0.00001");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("dsload_nonlinear_cube.inp", nonlinear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[4 * 3 + 2] -
                  linear_displacement) <=
                 1.0e-4 * fabs(linear_displacement),
             "小载荷 DSLOAD 压力非线性位移应与线性一致");
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 2 &&
                 result.max_free_residual < 1.0e-8,
             "DSLOAD 压力非线性静力应正常增量收敛");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    NL_CHECK(fabs(reaction_sum - 0.01) < 1.0e-9,
             "非线性 DSLOAD 压力总反力应平衡表面载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("dsload_amplitude_cube.inp", amplitude_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[4 * 3 + 2] -
                  0.5 * linear_displacement) <=
                 1.0e-4 * fabs(0.5 * linear_displacement),
             "DSLOAD 压力振幅末值 0.5 应按比例缩放");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非线性静力步中初始温度和 *TEMPERATURE 覆盖的节点温度 DAT 输出。
 */
static void test_nlgeom_temperature_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=TOP\n5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1e-4\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\nX0,1,1\n1,2,3\n4,3,3\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
        "*TEMPERATURE\nTOP,100.\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=TOP\nNT\n"
        "*NODE FILE\nNT\n*END STEP\n";
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_temp_nt.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1,
             "温度节点输出算例应来自非线性静力分析");
    snprintf(base, sizeof(base), "%s/nl_temp_nt", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "temperatures for set TOP and time"),
             "非线性 DAT 应包含节点温度块标题");
    NL_CHECK(file_contains(path, "         5  1.000000E+02") &&
                 file_contains(path, "         6  1.000000E+02") &&
                 file_contains(path, "         7  1.000000E+02") &&
                 file_contains(path, "         8  1.000000E+02"),
             "非线性节点温度应输出集合覆盖后的 100");
    NL_CHECK(!file_contains(path, "         1  2.000000E+01"),
             "NSET 过滤外的节点 1 不应写入温度块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -5  NDTEMP      1    1    0    0"),
             "非线性 FRD 应包含官方命名 NDTEMP 温度块头");
    NL_CHECK(file_contains(path, " -1         5 1.00000E+02") &&
                 file_contains(path, " -1         8 1.00000E+02"),
             "非线性 NDTEMP 应输出目标温度 100");
    NL_CHECK(file_contains(path, " -1         1 2.00000E+01"),
             "非线性 NDTEMP 未覆盖节点应输出初始温度 20");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查几何非线性静力步中节点转角 DAT/FRD 输出。
 */
static void test_nlgeom_rotation_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
        "*CLOAD\n2,1,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,ROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_beam_rot.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 &&
                 fabs(result.rotations[1 * 3 + 1]) > 1.0e-6,
             "非线性梁结果应保存非零节点转角");
    snprintf(base, sizeof(base), "%s/nl_beam_rot", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "rotations (rotx,roty,rotz) for set NALL"),
             "非线性 DAT 应包含节点转角块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  ROT         4    1"),
             "非线性 FRD 应包含节点转角块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 给出壳单元温度测试所用平面网格的节点坐标。
 * type：壳类型名称；coords：输出最多 8 个节点的 x、y 坐标。
 * 返回值：成功返回节点数量，未知类型返回 0。
 */
static int shell_temperature_coordinates(const char *type, double coords[8][2])
{
    int i;
    if (strcmp(type, "S3") == 0) {
        coords[0][0] = 0.0; coords[0][1] = 0.0;
        coords[1][0] = 1.0; coords[1][1] = 0.0;
        coords[2][0] = 0.0; coords[2][1] = 1.0;
        return 3;
    }
    if (strcmp(type, "S4") == 0 || strcmp(type, "S4R") == 0) {
        coords[0][0] = 0.0; coords[0][1] = 0.0;
        coords[1][0] = 1.0; coords[1][1] = 0.0;
        coords[2][0] = 1.0; coords[2][1] = 1.0;
        coords[3][0] = 0.0; coords[3][1] = 1.0;
        return 4;
    }
    if (strcmp(type, "S6") == 0) {
        coords[0][0] = 0.0; coords[0][1] = 0.0;
        coords[1][0] = 1.0; coords[1][1] = 0.0;
        coords[2][0] = 0.0; coords[2][1] = 1.0;
        coords[3][0] = 0.5; coords[3][1] = 0.0;
        coords[4][0] = 0.5; coords[4][1] = 0.5;
        coords[5][0] = 0.0; coords[5][1] = 0.5;
        return 6;
    }
    if (strcmp(type, "S8") == 0 || strcmp(type, "S8R") == 0) {
        coords[0][0] = 0.0; coords[0][1] = 0.0;
        coords[1][0] = 1.0; coords[1][1] = 0.0;
        coords[2][0] = 1.0; coords[2][1] = 1.0;
        coords[3][0] = 0.0; coords[3][1] = 1.0;
        coords[4][0] = 0.5; coords[4][1] = 0.0;
        coords[5][0] = 1.0; coords[5][1] = 0.5;
        coords[6][0] = 0.5; coords[6][1] = 1.0;
        coords[7][0] = 0.0; coords[7][1] = 0.5;
        return 8;
    }
    for (i = 0; i < 8; ++i) {
        coords[i][0] = 0.0;
        coords[i][1] = 0.0;
    }
    return 0;
}

/*
 * 构造梁单元几何非线性温度测试输入。
 * buffer、size：输出缓冲区和容量；type：B31/B32/B31R/B32R；
 * constrained：1 表示固定两端轴向位移，0 表示仅固定起点允许自由膨胀；
 * temperature_dependent：1 使用温度相关 *ELASTIC 与 *EXPANSION 数据。
 * 返回值：成功返回 1，缓冲区不足或未知类型返回 0。
 */
static int build_beam_temperature_input(char *buffer, size_t size,
                                        const char *type, int constrained,
                                        int temperature_dependent)
{
    size_t used = 0;
    int is_b32 = (strcmp(type, "B32") == 0 || strcmp(type, "B32R") == 0);
    int node_count = is_b32 ? 3 : 2;
    int i;
    int end_node = node_count;

    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,0,0\n", i + 1,
                           (double)i / (double)(node_count - 1))) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=EALL\n1", type)) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, ",%d", i + 1)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used, "\n%s",
                       temperature_dependent
                           ? "*MATERIAL,NAME=EL\n*ELASTIC\n"
                             "1000.,0.3,0.\n200.,0.3,100.\n"
                             "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
                           : "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                             "*EXPANSION\n1.e-5\n")) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
                       "0.1,0.05\n0.,1.,0.\n"
                       "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                       "*BOUNDARY\n1,1,6\n")) {
        return 0;
    }
    if (constrained &&
        !append_format(buffer, size, &used, "%d,1,1\n", end_node)) {
        return 0;
    }
    return append_format(buffer, size, &used,
                         "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                         "*NODE PRINT,NSET=NALL\nU\nRF\n"
                         "*EL PRINT,ELSET=EALL\nS\n*END STEP\n");
}

/*
 * 构造壳单元几何非线性温度测试输入。
 * buffer、size：输出缓冲区和容量；type：S3/S4/S4R/S6/S8/S8R；
 * constrained：1 表示固定全部节点平动，0 表示允许自由面内膨胀的约束；
 * temperature_dependent：1 使用温度相关 *ELASTIC 与 *EXPANSION 数据。
 * 返回值：成功返回 1，缓冲区不足或未知类型返回 0。
 */
static int build_shell_temperature_input(char *buffer, size_t size,
                                         const char *type, int constrained,
                                         int temperature_dependent)
{
    double coords[8][2];
    size_t used = 0;
    int node_count = shell_temperature_coordinates(type, coords);
    int i;
    const char *boundary;
    int free_triangle = (strcmp(type, "S3") == 0 ||
                         strcmp(type, "S6") == 0) ? 1 : 0;

    if (node_count <= 0) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,%.17g,0\n",
                           i + 1, coords[i][0], coords[i][1])) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=EALL\n1", type)) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, ",%d", i + 1)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used, "\n%s",
                       temperature_dependent
                           ? "*MATERIAL,NAME=EL\n*ELASTIC\n"
                             "1000.,0.3,0.\n200.,0.3,100.\n"
                             "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
                           : "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                             "*EXPANSION\n1.e-5\n")) {
        return 0;
    }
    boundary = constrained
                   ? "NALL,1,3\n"
                   : (free_triangle
                          ? "1,1,2\n2,2,2\n3,1,1\nNALL,3,6\n"
                          : "1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n");
    return append_format(buffer, size, &used,
                         "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
                         "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                         "*BOUNDARY\n%s"
                         "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                         "*NODE PRINT,NSET=NALL\nU\nRF\n"
                         "*EL PRINT,ELSET=EALL\nS\n*END STEP\n",
                         boundary);
}

/*
 * 测试桁架非线性静力温度载荷：自由膨胀、零温差、约束热应力和温度相关材料。
 */
static void test_nlgeom_nonsolid_temperature_truss(void)
{
    static const char *const free_constant =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const zero_delta =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,50.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,50.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const constrained_chain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n3,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const temp_dependent_free =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\n2,200.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const temp_dependent_constrained =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n3,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal = 1.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * thermal) - 1.0;
    double expected_dep;
    double thermal_dep = 2.0e-5 * 100.0;
    int i;
    int status;

    status = run_nl_case("nl_truss_temp_free.inp", free_constant, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-10,
             "桁架自由热膨胀位移应等于 Green-Lagrange 精确解");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "桁架自由热膨胀应力和自由方程残差应接近零");
    for (i = 0; i < 2 * 3; ++i) {
        NL_CHECK(fabs(result.reactions[i]) < 1.0e-8,
                 "桁架自由热膨胀反力应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_zero.inp", zero_delta, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3]) < 1.0e-12 &&
                 fabs(result.element_stress[0]) < 1.0e-9 &&
                 result.max_free_residual < 1.0e-8,
             "桁架零温差应保持零位移、零应力和自由方程平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_constrained.inp", constrained_chain,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3]) < 1.0e-12,
             "两端约束桁架中间节点位移应为零");
    NL_CHECK(fabs(result.element_stress[0] + 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.element_stress[6] + 1000.0 * thermal) <
                     1.0e-6,
             "两端约束桁架轴向热应力应等于 -E*alpha*ΔT");
    NL_CHECK(fabs(result.reactions[0] - 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.reactions[6] + 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.reactions[3]) < 1.0e-8,
             "两端约束桁架端部反力和平衡应正确");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expected_dep = sqrt(1.0 + 2.0 * thermal_dep) - 1.0;
    status = run_nl_case("nl_truss_temp_dep_free.inp", temp_dependent_free,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected_dep) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-8,
             "桁架温度相关平均温度自由热膨胀应按 secant 热应变解析");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_dep_constrained.inp",
                         temp_dependent_constrained, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_stress[0] + 200.0 * thermal_dep) < 1.0e-6 &&
                 fabs(result.element_stress[6] + 200.0 * thermal_dep) <
                     1.0e-6,
             "桁架温度相关约束热应力应使用 E(100) 与 secant 膨胀系数");
    NL_CHECK(fabs(result.reactions[0] - 200.0 * thermal_dep) < 1.0e-6,
             "桁架温度相关约束热反力应等于 E*A*alpha_eff*ΔT");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 B31/B32/B31R/B32R 非线性温度载荷自由膨胀、轴向热应力和 B32 权重。
 */
static void test_nlgeom_nonsolid_temperature_beams(void)
{
    static const char *const types[4] = {"B31", "B32", "B31R", "B32R"};
    static const char *const weighted_b32 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n400.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.5e-5,100.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "1.,1.\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n3,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\n1,100.\n2,0.\n3,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal = 1.0e-5 * 100.0;
    double thermal_dep = 2.0e-5 * 100.0;
    int t;
    int status;

    for (t = 0; t < 4; ++t) {
        int is_b32 = (t == 1 || t == 3);
        double end_displacement;
        double mid_displacement = 0.0;
        double end_reaction;

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                0, 0),
                   "构造梁自由热膨胀输入失败");
        status = run_nl_case("nl_beam_temp_free.inp", text, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        end_displacement = result.displacements[(is_b32 ? 2 : 1) * 3];
        if (is_b32) {
            mid_displacement = result.displacements[1 * 3];
        }
        NL_CHECK(fabs(end_displacement - thermal) < 1.0e-9 &&
                     fabs(mid_displacement -
                          (is_b32 ? 0.5 * thermal : 0.0)) < 1.0e-9 &&
                     fabs(result.element_stress[0]) < 1.0e-7,
                 "梁类型自由热膨胀位移和应力应满足局部小应变解析");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                1, 0),
                   "构造梁约束热应力输入失败");
        status = run_nl_case("nl_beam_temp_constrained.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        end_reaction = result.reactions[(is_b32 ? 2 : 1) * 3];
        NL_CHECK(fabs(result.element_stress[0] + 1000.0 * thermal) <
                     1.0e-6 &&
                     fabs(result.reactions[0] - 0.005 * 1000.0 * thermal) <
                         1.0e-7 &&
                     fabs(end_reaction + 0.005 * 1000.0 * thermal) <
                         1.0e-7,
                 "梁约束轴向热应力与反力应等于 -E*alpha*ΔT 和 E*A*alpha*ΔT");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                0, 1),
                   "构造温度相关梁自由热膨胀输入失败");
        status = run_nl_case("nl_beam_temp_dep_free.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        if (is_b32) {
            mid_displacement = result.displacements[1 * 3];
        }
        NL_CHECK(fabs(result.displacements[(is_b32 ? 2 : 1) * 3] -
                      thermal_dep) < 1.0e-9 &&
                     fabs(mid_displacement -
                          (is_b32 ? 0.5 * thermal_dep : 0.0)) < 1.0e-9 &&
                     fabs(result.element_stress[0]) < 1.0e-7,
                 "温度相关梁自由热膨胀应按平均温度 secant 热应变解析");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                1, 1),
                   "构造温度相关梁约束热应力输入失败");
        status = run_nl_case("nl_beam_temp_dep_constrained.inp", text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.element_stress[0] + 200.0 * thermal_dep) <
                     1.0e-6,
                 "温度相关梁约束热应力应使用 E(100) 与 secant 膨胀系数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_nl_case("nl_beam_temp_b32_weighted.inp", weighted_b32,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_stress[0] + 0.4) < 1.0e-8,
             "B32 温度相关材料应按 (1,4,1)/6 加权平均温度解析");
    NL_CHECK(fabs(result.reactions[0] - 0.4) < 1.0e-8 &&
                 fabs(result.reactions[6] + 0.4) < 1.0e-8,
             "B32 加权平均温度热轴力反力应等于 E*A*alpha_eff*ΔT");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 S3/S4/S4R/S6/S8/S8R 非线性温度载荷自由膨胀、约束热应力和温度相关材料。
 */
static void test_nlgeom_nonsolid_temperature_shells(void)
{
    static const char *const types[6] = {"S3", "S4", "S4R",
                                         "S6", "S8", "S8R"};
    static const char *const nodal_thickness_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*NODAL THICKNESS\nNALL,0.2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.2\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double coords[8][2];
    double thermal = 1.0e-5 * 100.0;
    double thermal_dep = 2.0e-5 * 100.0;
    double constrained_stress = -1000.0 * thermal / (1.0 - 0.3);
    double constrained_dep = -200.0 * thermal_dep / (1.0 - 0.3);
    int node_count;
    int t;
    int i;
    int ip;
    int status;

    for (t = 0; t < 6; ++t) {
        int point_count;

        node_count = shell_temperature_coordinates(types[t], coords);
        NL_REQUIRE(node_count > 0, "壳类型节点坐标无效");

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 0, 0),
                   "构造壳自由热膨胀输入失败");
        status = run_nl_case("nl_shell_temp_free.inp", text, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            NL_CHECK(fabs(result.displacements[i * 3] -
                          thermal * coords[i][0]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 1] -
                              thermal * coords[i][1]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 2]) < 1.0e-10,
                     "壳自由热膨胀位移应为均匀面内膨胀");
        }
        point_count = result.element_ip_count[0];
        for (ip = 0; ip < point_count; ++ip) {
            for (i = 0; i < 6; ++i) {
                NL_CHECK(fabs(result.element_stress[ip * 6 + i]) < 1.0e-8,
                         "壳自由热膨胀积分点应力应接近零");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 1, 0),
                   "构造壳约束热应力输入失败");
        status = run_nl_case("nl_shell_temp_constrained.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        point_count = result.element_ip_count[0];
        for (ip = 0; ip < point_count; ++ip) {
            NL_CHECK(fabs(result.element_stress[ip * 6] -
                          constrained_stress) < 1.0e-5 &&
                         fabs(result.element_stress[ip * 6 + 1] -
                              constrained_stress) < 1.0e-5 &&
                         fabs(result.element_stress[ip * 6 + 3]) < 1.0e-7 &&
                         fabs(result.element_stress[ip * 6 + 4]) < 1.0e-7 &&
                         fabs(result.element_stress[ip * 6 + 5]) < 1.0e-7,
                     "壳约束双轴热应力应等于 -E*alpha*ΔT/(1-ν)");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 0, 1),
                   "构造温度相关壳自由热膨胀输入失败");
        status = run_nl_case("nl_shell_temp_dep_free.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            NL_CHECK(fabs(result.displacements[i * 3] -
                          thermal_dep * coords[i][0]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 1] -
                              thermal_dep * coords[i][1]) < 1.0e-10,
                     "温度相关壳自由热膨胀应使用 secant 热应变");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 1, 1),
                   "构造温度相关壳约束热应力输入失败");
        status = run_nl_case("nl_shell_temp_dep_constrained.inp", text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.element_stress[0] - constrained_dep) < 1.0e-5 &&
                     fabs(result.element_stress[1] - constrained_dep) <
                         1.0e-5,
                 "温度相关壳约束双轴热应力应使用平均温度 E 与 secant 膨胀系数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_nl_case("nl_shell_temp_nodal_thickness.inp",
                         nodal_thickness_input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[2 * 3] - thermal) < 1.0e-10 &&
                 fabs(result.displacements[2 * 3 + 1] - thermal) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-8,
             "壳节点厚度自由热膨胀应与等厚线性路径一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试非线性温度大变形自由膨胀精确解、*STATIC,DIRECT 增量历史和残差平衡。
 */
static void test_nlgeom_nonsolid_temperature_direct(void)
{
    static const char *const truss_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.25,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const beam_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,10.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,10.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected = sqrt(1.0 + 2.0 * 1.0e-3 * 100.0) - 1.0;
    int i;
    int status;

    status = run_nl_case("nl_truss_temp_direct.inp", truss_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 4 &&
                 spec.static_direct == 1,
             "桁架温度 DIRECT 应恰好完成四个固定增量");
    for (i = 0; i < result.history_count; ++i) {
        NL_CHECK(result.history_increments[i] == i + 1 &&
                     fabs(result.history_times[i] -
                          0.25 * (double)(i + 1)) < 1.0e-12 &&
                     result.history_iterations[i] >= 1 &&
                     result.history_residuals[i] < 1.0e-8,
                 "桁架温度 DIRECT 增量历史应逐级加载到目标温度");
    }
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-9,
             "桁架大温差自由热膨胀应满足 lambda=sqrt(1+2*alpha*ΔT)");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-7 &&
                 fabs(result.reactions[0]) < 1.0e-7 &&
                 result.max_free_residual < 1.0e-8,
             "桁架大温差自由热膨胀应力和反力应接近零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_beam_temp_direct.inp", beam_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 2 &&
                 fabs(result.displacements[2 * 3] - 0.01) < 1.0e-9 &&
                 fabs(result.displacements[1 * 3] - 0.005) < 1.0e-9 &&
                 fabs(result.element_stress[0]) < 1.0e-7,
             "梁大温差自由热膨胀应按局部小应变精确解线性分布");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_shell_temp_direct.inp", shell_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 2 &&
                 fabs(result.displacements[3] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[7] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[10] - 0.01) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-7,
             "壳大温差自由热膨胀应按局部小应变精确解均匀膨胀");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试温度载荷与机械/离心/分布/重力/压力组合下非线性与线性小载荷结果一致性。
 */
static void test_nlgeom_nonsolid_temperature_consistency(void)
{
    static const char *const truss_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP%s\n*STATIC\n*CLOAD\n2,1,0.1\n*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const centrif_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP%s\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const beam_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\n1,P2,1.e-7\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_gravity_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\nEALL,GRAV,1.e-4,0.,0.,-1.\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_pressure_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\n1,P,1.e-4\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char linear[4096];
    char nonlinear[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_u;
    double linear_v;
    double linear_w;
    double linear_stress;
    int status;
    int written;

    written = snprintf(linear, sizeof(linear), truss_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造桁架线性温度输入失败");
    status = run_nl_case("nl_temp_cons_truss_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), truss_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造桁架非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_truss_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-7 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-8,
             "小载荷小温差桁架非线性位移和轴力应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), centrif_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造桁架离心线性温度输入失败");
    status = run_nl_case("nl_temp_cons_centrif_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), centrif_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造桁架离心非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_centrif_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与离心组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), beam_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造梁分布载荷线性温度输入失败");
    status = run_nl_case("nl_temp_cons_beam_lin.inp", linear, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), beam_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造梁分布载荷非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_beam_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 1.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与梁分布载荷组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), shell_gravity_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造壳重力线性温度输入失败");
    status = run_nl_case("nl_temp_cons_gravity_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), shell_gravity_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造壳重力非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_gravity_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 1.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与壳重力组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), shell_pressure_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造壳压力线性温度输入失败");
    status = run_nl_case("nl_temp_cons_pressure_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), shell_pressure_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造壳压力非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_pressure_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 5.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 5.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 5.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与壳压力组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试温度相关弹性模量在非实体单元中的刚度变化（膨胀系数为零）。
 */
static void test_nlgeom_nonsolid_temperature_stiffness(void)
{
    static const char *const temp_dependent =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const constant_200 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n200.,0.3\n*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const constant_1000 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double dependent_u;
    double dependent_stress;
    double reference_u;
    double constant_u;
    int status;

    status = run_nl_case("nl_temp_stiffness_dep.inp", temp_dependent, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    dependent_u = result.displacements[3];
    dependent_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_temp_stiffness_200.inp", constant_200, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    reference_u = result.displacements[3];
    NL_CHECK(fabs(dependent_u - reference_u) < 1.0e-10 &&
                 fabs(dependent_stress - result.element_stress[0]) <
                     1.0e-8,
             "温度相关 E 在目标温度处应等于常值 E(100)=200 的刚度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_temp_stiffness_1000.inp", constant_1000, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    constant_u = result.displacements[3];
    NL_CHECK(dependent_u > 2.0 * constant_u,
             "温度加载后温度相关 E 应使桁架轴向位移显著增大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试非实体非线性温度载荷的错误边界和组合限制。
 */
static void test_nlgeom_nonsolid_temperature_errors(void)
{
    static const char *const spring_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const hyperelastic_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n4,1,1\n5,1,1\n8,1,1\n"
        "2,2,2\n5,2,2\n6,2,2\n2,3,3\n3,3,3\n4,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const plane_input =
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,2\n4,1,1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const axisymmetric_input =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,2,2\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const tied_truss_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
        "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
        "*NSET,NSET=NSLAV\n9,10,11,12\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*ELEMENT,TYPE=T3D2,ELSET=TRUSS\n3,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=TRUSS,MATERIAL=M\n1.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    const char *inputs[5] = {spring_input, hyperelastic_input, plane_input,
                             axisymmetric_input, tied_truss_input};
    const char *tokens[5] = {"连接", "超弹性", "二维实体", "二维实体",
                             "接触"};
    const char *messages[5] = {
        "连接单元非线性温度载荷应明确报错",
        "超弹性材料非线性温度载荷应明确报错",
        "平面实体的非线性温度载荷应明确报错",
        "轴对称实体的非线性温度载荷应明确报错",
        "接触或绑定与非实体温度组合应明确报错"};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < 5; ++i) {
        status = run_nl_case("nl_temp_error.inp", inputs[i], &model, &spec,
                             &result, &error);
        NL_CHECK(status != CCX_OK && strstr(error.message, tokens[i]) != NULL,
                 messages[i]);
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试八种二维完全积分实体在 *STEP,NLGEOM 下的正例及小载荷线性一致性。
 * 对 CPE3/CPE4/CPE6/CPE8 和 CAX3/CAX4/CAX6/CAX8 单单元施加小幅集中力，
 * 比较几何非线性与线性静力位移、反力、积分点应力和 Green-Lagrange 应变
 * 在小载荷下的一致性。
 */
static void test_2d_nlgeom_element_types(void)
{
    char linear_text[8192];
    char nonlinear_text[8192];
    char name[128];
    int i;

    for (i = 0; i < 8; ++i) {
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxModel nonlinear_model;
        CcxAnalysisSpec nonlinear_spec;
        CcxStaticResult nonlinear_result;
        CcxError error;
        size_t dof_count;
        size_t stress_count;
        double difference;
        double scale;
        int status;

        snprintf(linear_text, sizeof(linear_text),
                 "%s"
                 "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP\n*STATIC\n1.,1.\n*CLOAD\n%s"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_meshes[i], nl_2d_sections[i],
                 nl_2d_boundaries[i], nl_2d_loads[i]);
        snprintf(nonlinear_text, sizeof(nonlinear_text),
                 "%s"
                 "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP,NLGEOM\n*STATIC\n1.,1.\n*CLOAD\n%s"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_meshes[i], nl_2d_sections[i],
                 nl_2d_boundaries[i], nl_2d_loads[i]);
        snprintf(name, sizeof(name), "nl_2d_type_%s_linear.inp",
                 nl_2d_type_names[i]);
        status = run_nl_case(name, linear_text, &linear_model, &linear_spec,
                             &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(name, sizeof(name), "nl_2d_type_%s_nlgeom.inp",
                 nl_2d_type_names[i]);
        status = run_nl_case(name, nonlinear_text, &nonlinear_model,
                             &nonlinear_spec, &nonlinear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nonlinear_result.is_nonlinear == 1 &&
                     linear_result.is_nonlinear == 0,
                 "二维完全积分单元应分别走非线性与线性静力路径");

        dof_count = (size_t)linear_model.node_count * 3;
        stress_count =
            (size_t)linear_result.element_ip_offset[linear_model.element_count] *
            6;
        scale = fmax(array_max_abs_value(linear_result.displacements, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.displacements, nonlinear_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维几何非线性位移应与线性静力一致");
        scale = fmax(array_max_abs_value(linear_result.reactions, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, nonlinear_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维几何非线性反力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_stress, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_stress, nonlinear_result.element_stress,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维几何非线性应力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_strain, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_strain, nonlinear_result.element_strain,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维几何非线性应变应与线性静力一致");

        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&nonlinear_result);
        ccx_analysis_spec_free(&nonlinear_spec);
        ccx_model_free(&nonlinear_model);
    }
}

/*
 * 测试四种平面应力完全积分实体在 *STEP,NLGEOM 下的正例及小载荷线性一致性。
 * 对 CPS3/CPS4/CPS6/CPS8 单单元施加小幅集中力，比较几何非线性与线性静力
 * 位移、反力、积分点应力和 Green-Lagrange 应变在小载荷下的一致性。
 */
static void test_2d_nlgeom_plane_stress_types(void)
{
    char linear_text[8192];
    char nonlinear_text[8192];
    char name[128];
    int i;

    for (i = 0; i < 4; ++i) {
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxModel nonlinear_model;
        CcxAnalysisSpec nonlinear_spec;
        CcxStaticResult nonlinear_result;
        CcxError error;
        size_t dof_count;
        size_t stress_count;
        double difference;
        double scale;
        int status;

        snprintf(linear_text, sizeof(linear_text),
                 "%s"
                 "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP\n*STATIC\n1.,1.\n*CLOAD\n%s"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_cps_meshes[i], nl_2d_sections[i],
                 nl_2d_boundaries[i], nl_2d_loads[i]);
        snprintf(nonlinear_text, sizeof(nonlinear_text),
                 "%s"
                 "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP,NLGEOM\n*STATIC\n1.,1.\n*CLOAD\n%s"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_cps_meshes[i], nl_2d_sections[i],
                 nl_2d_boundaries[i], nl_2d_loads[i]);
        snprintf(name, sizeof(name), "nl_2d_cps_type_%s_linear.inp",
                 nl_2d_cps_type_names[i]);
        status = run_nl_case(name, linear_text, &linear_model, &linear_spec,
                             &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(name, sizeof(name), "nl_2d_cps_type_%s_nlgeom.inp",
                 nl_2d_cps_type_names[i]);
        status = run_nl_case(name, nonlinear_text, &nonlinear_model,
                             &nonlinear_spec, &nonlinear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nonlinear_result.is_nonlinear == 1 &&
                     linear_result.is_nonlinear == 0,
                 "平面应力完全积分单元应分别走非线性与线性静力路径");

        dof_count = (size_t)linear_model.node_count * 3;
        stress_count =
            (size_t)linear_result.element_ip_offset[linear_model.element_count] *
            6;
        scale = fmax(array_max_abs_value(linear_result.displacements, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.displacements, nonlinear_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下平面应力几何非线性位移应与线性静力一致");
        scale = fmax(array_max_abs_value(linear_result.reactions, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, nonlinear_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下平面应力几何非线性反力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_stress, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_stress, nonlinear_result.element_stress,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下平面应力几何非线性应力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_strain, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_strain, nonlinear_result.element_strain,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下平面应力几何非线性应变应与线性静力一致");

        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&nonlinear_result);
        ccx_analysis_spec_free(&nonlinear_spec);
        ccx_model_free(&nonlinear_model);
    }
}

/*
 * 测试二维几何非线性的组合限制：二维几何非线性与塑性/蠕变/超弹性/温度/
 * 接触/绑定组合均应明确报错，其中材料、温度和接触组合同时覆盖平面应变、
 * 平面应力与二维减缩单元。
 */
static void test_2d_nlgeom_rejections(void)
{
    static const char *const plastic_material =
        "*ELASTIC\n1000.,0.3\n*PLASTIC\n10.,0.\n20.,0.1\n";
    static const char *const creep_material =
        "*ELASTIC\n1000.,0.3\n*CREEP,LAW=NORTON\n1.e-5,1.,0.\n";
    static const char *const hyper_temp_material =
        "*HYPERELASTIC,NEO HOOKE\n50.,0.001\n*EXPANSION\n1.e-5\n";
    static const char *const elastic_material =
        "*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n";
    static const char *const tie_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const contact_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    /* 二维减缩单元几何非线性与塑性、蠕变及温度组合应明确拒绝。 */
    {
        const char *material_texts[2] = {
            plastic_material, creep_material
        };
        const char *material_tokens[2] = {
            "塑性或蠕变", "塑性或蠕变"
        };
        for (i = 0; i < 4; ++i) {
            int material_index;

            for (material_index = 0; material_index < 2; ++material_index) {
                snprintf(text, sizeof(text),
                         "%s*MATERIAL,NAME=M\n%s"
                         "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                         "*BOUNDARY\n%s"
                         "*STEP,NLGEOM\n*STATIC\n*CLOAD\n%s*END STEP\n",
                         nl_2d_reduced_meshes[i],
                         material_texts[material_index],
                         nl_2d_reduced_sections[i],
                         nl_2d_reduced_boundaries[i],
                         nl_2d_reduced_loads[i]);
                snprintf(name, sizeof(name),
                         "nl_2d_reject_red_%s_mat%d.inp",
                         nl_2d_reduced_type_names[i], material_index);
                status = run_nl_case(name, text, &model, &spec, &result,
                                     &error);
                NL_CHECK(status != CCX_OK &&
                             strstr(error.message,
                                    material_tokens[material_index]) != NULL,
                         "二维减缩单元几何非线性与材料非线性组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                     "*EXPANSION\n1.e-5\n"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n%s"
                     "*STEP,NLGEOM\n*STATIC\n*CLOAD\n%s"
                     "*TEMPERATURE\nNALL,100.\n*END STEP\n",
                     nl_2d_reduced_meshes[i], nl_2d_reduced_sections[i],
                     nl_2d_reduced_boundaries[i],
                     nl_2d_reduced_loads[i]);
            snprintf(name, sizeof(name), "nl_2d_reject_red_%s_temp.inp",
                     nl_2d_reduced_type_names[i]);
            status = run_nl_case(name, text, &model, &spec, &result, &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, "温度载荷") != NULL,
                     "二维减缩单元几何非线性与温度载荷组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    /* 二维几何非线性与塑性、蠕变、超弹性温度及接触/绑定组合应拒绝。 */
    {
        const char *material_texts[4] = {
            plastic_material, creep_material, hyper_temp_material,
            elastic_material
        };
        const char *mesh_texts[4] = {
            nl_2d_meshes[1], nl_2d_meshes[5], nl_2d_meshes[1],
            nl_2d_meshes[1]
        };
        const char *boundary_texts[4] = {
            nl_2d_boundaries[1], nl_2d_boundaries[5],
            nl_2d_boundaries[1], nl_2d_boundaries[1]
        };
        const char *load_texts[4] = {
            nl_2d_loads[1], nl_2d_loads[5], nl_2d_loads[1],
            nl_2d_loads[1]
        };
        const char *extras[4] = {
            "", "", "*TEMPERATURE\nNALL,100.\n",
            "*TEMPERATURE\nNALL,100.\n"
        };
        const char *tokens[4] = {
            "塑性或蠕变", "塑性或蠕变", "温度载荷", "温度载荷"
        };
        for (i = 0; i < 4; ++i) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n%s"
                     "*STEP,NLGEOM\n*STATIC\n*CLOAD\n%s%s*END STEP\n",
                     mesh_texts[i], material_texts[i],
                     (i == 1) ? "" : "1.\n", boundary_texts[i],
                     load_texts[i], extras[i]);
            snprintf(name, sizeof(name), "nl_2d_reject_material_%d.inp", i);
            status = run_nl_case(name, text, &model, &spec, &result, &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, tokens[i]) != NULL,
                     "二维几何非线性与材料/温度组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        const char *material_texts[4] = {
            plastic_material, creep_material, hyper_temp_material,
            elastic_material
        };
        const char *extras[4] = {
            "", "", "*TEMPERATURE\nNALL,100.\n",
            "*TEMPERATURE\nNALL,100.\n"
        };
        const char *tokens[4] = {
            "塑性或蠕变", "塑性或蠕变", "温度载荷", "温度载荷"
        };

        /* 平面应力 CPS4 与塑性、蠕变、超弹性、温度组合也应拒绝。 */
        for (i = 0; i < 4; ++i) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                     "*BOUNDARY\n%s"
                     "*STEP,NLGEOM\n*STATIC\n*CLOAD\n%s%s*END STEP\n",
                     nl_2d_cps_meshes[1], material_texts[i],
                     nl_2d_boundaries[1], nl_2d_loads[1], extras[i]);
            snprintf(name, sizeof(name),
                     "nl_2d_reject_plane_material_%d.inp", i);
            status = run_nl_case(name, text, &model, &spec, &result, &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, tokens[i]) != NULL,
                     "平面应力几何非线性与材料/温度组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const element_types[4] = {
            "CPE4", "CPS4", "CPE4R", "CPS4R"
        };
        const char *templates[2] = {tie_input, contact_input};
        char input[8192];
        int template_index;
        int type_index;

        for (template_index = 0; template_index < 2; ++template_index) {
            for (type_index = 0; type_index < 4; ++type_index) {
                if (!replace_substring_copy(
                        input, sizeof(input), templates[template_index],
                        "CPE4", element_types[type_index])) {
                    NL_CHECK(0, "二维接触拒绝输入类型替换失败");
                    continue;
                }
                snprintf(name, sizeof(name),
                         "nl_2d_reject_contact_%d_%d.inp", template_index,
                         type_index);
                status = run_nl_case(name, input, &model, &spec, &result,
                                     &error);
                NL_CHECK(status != CCX_OK &&
                             strstr(error.message, "接触或绑定") != NULL,
                         "二维几何非线性（含平面应力和减缩单元）与接触/绑定"
                         "组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}

/*
 * 测试平面应变 CPE4 均质大变形 StVK 解析解：双轴规定位移和单轴横向自由
 * 伸缩两种工况，检查 Green-Lagrange 应变、第二 Piola-Kirchhoff 应力转换的
 * Cauchy 应力、反力以及小载荷/大变形一致性。
 */
static void test_2d_nlgeom_plane_strain_analytical(void)
{
    static const char *const biaxial_input =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "7,0,2\n8,1,2\n9,2,2\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*NSET,NSET=LEFT\n1,4,7\n*NSET,NSET=RIGHT\n3,6,9\n"
        "*NSET,NSET=BOT\n1,2,3\n*NSET,NSET=TOP\n7,8,9\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    static const char *const uniaxial_input =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "7,0,2\n8,1,2\n9,2,2\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*NSET,NSET=LEFT\n1,4,7\n*NSET,NSET=RIGHT\n3,6,9\n"
        "*NSET,NSET=BOT\n1,2,3\n*NSET,NSET=TOP\n7,8,9\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*BOUNDARY\nTOP,2,2,0.2\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double d11 = lambda + 2.0 * shear;
    const double d12 = lambda;
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double sxx = d11 * exx + d12 * eyy;
    const double syy = d12 * exx + d11 * eyy;
    const double szz = d12 * (exx + eyy);
    const double jacobian = lx * ly;
    double uniaxial_lx;
    double uniaxial_exx;
    double uniaxial_syy;
    double uniaxial_szz;
    double uniaxial_jacobian;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    double tolerance;
    int status;
    int i;

    status = run_nl_case("nl_2d_plane_biaxial.inp", biaxial_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-10 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "平面应变双轴变形 Green-Lagrange 应变应与解析解一致");
    tolerance = 1.0e-8;
    NL_CHECK(fabs(result.element_stress[0] -
                      lx * lx * sxx / jacobian) <
                     tolerance * fmax(1.0, fabs(lx * lx * sxx / jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * syy / jacobian) <
                     tolerance * fmax(1.0, fabs(ly * ly * syy / jacobian)) &&
                 fabs(result.element_stress[2] - szz / jacobian) <
                     tolerance * fmax(1.0, fabs(szz / jacobian)) &&
                 fabs(result.element_stress[3]) < 1.0e-8,
             "平面应变 Cauchy 应力应与 F*S*F^T/J 解析变换一致");
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lx * sxx * 2.0;
    NL_CHECK(fabs(sum_right - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变右边界 x 反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变左边界 x 反力应与右边界平衡");
    expected = ly * syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变顶边 y 反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应变双轴大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    uniaxial_exx = -(poisson / (1.0 - poisson)) * 0.105;
    uniaxial_lx = sqrt(1.0 + 2.0 * uniaxial_exx);
    uniaxial_syy = d12 * uniaxial_exx + d11 * 0.105;
    uniaxial_szz = d12 * (uniaxial_exx + 0.105);
    uniaxial_jacobian = uniaxial_lx * 1.1;
    status = run_nl_case("nl_2d_plane_uniaxial.inp", uniaxial_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (uniaxial_lx - 1.0) * 2.0) < 1.0e-8,
             "平面应变单轴横向自由伸缩位移应与解析 λx 一致");
    NL_CHECK(fabs(result.element_strain[0] - uniaxial_exx) < 1.0e-9 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12,
             "平面应变单轴 Green-Lagrange 应变应与解析解一致");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-7 &&
                 fabs(result.element_stress[1] -
                      1.1 * 1.1 * uniaxial_syy / uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_syy / uniaxial_jacobian)) &&
                 fabs(result.element_stress[2] -
                      uniaxial_szz / uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_szz / uniaxial_jacobian)),
             "平面应变单轴 Sxx=0 与 Cauchy 应力应满足解析变换");
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-7,
             "平面应变单轴自由侧边 x 反力应为零");
    expected = 1.1 * uniaxial_syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变单轴顶边反力应等于 λy*Syy*W*t");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应力 CPS4 均质大变形 StVK 解析解：双轴规定位移和单轴横向自由
 * 伸缩两种工况，检查面外条件 Szz=0 确定的 Ezz 与厚度伸长、面内
 * Green-Lagrange 应变、Cauchy 应力、反力平衡以及自由方程残差。
 */
static void test_2d_nlgeom_plane_stress_analytical(void)
{
    char biaxial_input[8192];
    char uniaxial_input[8192];
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double ezz = -(lambda / (lambda + 2.0 * shear)) * (exx + eyy);
    const double lz = sqrt(1.0 + 2.0 * ezz);
    const double sxx = lambda * (exx + eyy + ezz) + 2.0 * shear * exx;
    const double syy = lambda * (exx + eyy + ezz) + 2.0 * shear * eyy;
    const double szz = lambda * (exx + eyy + ezz) + 2.0 * shear * ezz;
    const double jacobian = lx * ly * lz;
    double uniaxial_eyy = 0.105;
    double uniaxial_exx = -poisson * uniaxial_eyy;
    double uniaxial_ezz = uniaxial_exx;
    double uniaxial_lx = sqrt(1.0 + 2.0 * uniaxial_exx);
    double uniaxial_ly = sqrt(1.0 + 2.0 * uniaxial_eyy);
    double uniaxial_lz = sqrt(1.0 + 2.0 * uniaxial_ezz);
    double uniaxial_syy = young * uniaxial_eyy;
    double uniaxial_jacobian =
        uniaxial_lx * uniaxial_ly * uniaxial_lz;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    int status;
    int i;

    snprintf(biaxial_input, sizeof(biaxial_input),
             "%s"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_plane_stress_biaxial.inp", biaxial_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2] - ezz) < 1.0e-10 &&
                 fabs(result.element_strain[3]) < 1.0e-10 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "平面应力双轴变形 Green-Lagrange 应变应含 Szz=0 确定的 Ezz");
    NL_CHECK(fabs(result.element_stress[0] - lx * lx * sxx / jacobian) <
                     1.0e-8 * fmax(1.0, fabs(lx * lx * sxx / jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * syy / jacobian) <
                     1.0e-8 * fmax(1.0, fabs(ly * ly * syy / jacobian)) &&
                 fabs(result.element_stress[2] -
                      lz * lz * szz / jacobian) < 1.0e-8 &&
                 fabs(result.element_stress[3]) < 1.0e-8,
             "平面应力 Cauchy 应力应满足 F*S*F^T/J 且 σzz 近似为零");
    NL_CHECK(fabs(1.0 + 2.0 * ezz - lz * lz) < 1.0e-14 &&
                 lz > 0.0,
             "平面应力厚度伸长应满足 λz=sqrt(1+2*Ezz)");
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lx * sxx * 2.0;
    NL_CHECK(fabs(sum_right - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应力右边界 x 反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应力左边界 x 反力应与右边界平衡");
    expected = ly * syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应力顶边 y 反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应力双轴大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(uniaxial_input, sizeof(uniaxial_input),
             "%s"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,0.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_plane_stress_uniaxial.inp", uniaxial_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (uniaxial_lx - 1.0) * 2.0) < 1.0e-8,
             "平面应力单轴横向自由收缩位移应与解析 λx 一致");
    NL_CHECK(fabs(result.element_strain[0] - uniaxial_exx) < 1.0e-9 &&
                 fabs(result.element_strain[1] - uniaxial_eyy) <
                     1.0e-9 &&
                 fabs(result.element_strain[2] - uniaxial_ezz) <
                     1.0e-9 &&
                 fabs(result.element_strain[3]) < 1.0e-10,
             "平面应力单轴 Ezz=Exx=-ν*Eyy 的 Green-Lagrange 应变应一致");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-6 &&
                 fabs(result.element_stress[1] -
                      uniaxial_ly * uniaxial_ly * uniaxial_syy /
                          uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_syy / uniaxial_jacobian)) &&
                 fabs(result.element_stress[2]) < 1.0e-6,
             "平面应力单轴 Sxx=Szz=0 与 Cauchy 应力应满足解析变换");
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-7,
             "平面应力单轴自由侧边 x 反力应为零");
    expected = uniaxial_ly * uniaxial_syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应力单轴顶边反力应等于 λy*Syy*W*t");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试轴对称 CAX4 均质大变形 StVK 解析解：u_r=a*r、u_z=b*z 时
 * λr=λθ=1+a、λz=1+b，检查 Green-Lagrange 应变、Cauchy 应力以及
 * 径向/轴向反力虚功恒等式，并验证均匀轴向刚体平移零应力。
 */
static void test_2d_nlgeom_axisymmetric_analytical(void)
{
    static const char *const homogeneous_input =
        "*NODE,NSET=NALL\n"
        "1,1,0\n2,1.5,0\n3,2,0\n"
        "4,1,0.5\n5,1.5,0.5\n6,2,0.5\n"
        "7,1,1\n8,1.5,1\n9,2,1\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n"
        "1,1,1,0.1\n2,1,1,0.15\n3,1,1,0.2\n4,1,1,0.1\n"
        "6,1,1,0.2\n7,1,1,0.1\n8,1,1,0.15\n9,1,1,0.2\n"
        "1,2,2,0.\n2,2,2,0.\n3,2,2,0.\n4,2,2,0.025\n"
        "6,2,2,0.025\n7,2,2,0.05\n8,2,2,0.05\n9,2,2,0.05\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    static const char *const translation_input =
        "*NODE,NSET=NALL\n"
        "1,1,0\n2,1.5,0\n3,2,0\n"
        "4,1,0.5\n5,1.5,0.5\n6,2,0.5\n"
        "7,1,1\n8,1.5,1\n9,2,1\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n"
        "1,1,1,0.\n2,1,1,0.\n3,1,1,0.\n4,1,1,0.\n"
        "6,1,1,0.\n7,1,1,0.\n8,1,1,0.\n9,1,1,0.\n"
        "1,2,2,0.3\n2,2,2,0.3\n3,2,2,0.3\n4,2,2,0.3\n"
        "6,2,2,0.3\n7,2,2,0.3\n8,2,2,0.3\n9,2,2,0.3\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    const double pi = 3.14159265358979323846;
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double d11 = lambda + 2.0 * shear;
    const double d12 = lambda;
    const double lr = 1.1;
    const double lz = 1.05;
    const double err = 0.5 * (lr * lr - 1.0);
    const double ezz = 0.5 * (lz * lz - 1.0);
    const double srr = d11 * err + d12 * ezz + d12 * err;
    const double saz = d12 * err + d11 * ezz + d12 * err;
    const double sth = d12 * err + d12 * ezz + d11 * err;
    const double jacobian = lr * lr * lz;
    const double volume0 = 3.0 * pi;
    const double expected_radial = lr * (srr + sth) * volume0;
    const double expected_axial = lz * saz * volume0;
    const double node_radius[9] = {1.0, 1.5, 2.0, 1.0, 1.5, 2.0,
                                   1.0, 1.5, 2.0};
    const double node_z[9] = {0.0, 0.0, 0.0, 0.5, 0.5, 0.5,
                              1.0, 1.0, 1.0};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double radial_sum = 0.0;
    double axial_sum = 0.0;
    int status;
    int i;

    status = run_nl_case("nl_2d_axisym_homogeneous.inp", homogeneous_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(5 - 1) * 3 + 0] - 0.15) < 1.0e-10 &&
                 fabs(result.displacements[(5 - 1) * 3 + 1] - 0.025) <
                     1.0e-10,
             "轴对称均匀变形自由内节点位移应与 u_r=a*r、u_z=b*z 一致");
    NL_CHECK(fabs(result.element_strain[0] - err) < 1.0e-10 &&
                 fabs(result.element_strain[1] - ezz) < 1.0e-10 &&
                 fabs(result.element_strain[2] - err) < 1.0e-10 &&
                 fabs(result.element_strain[3]) < 1.0e-10 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "轴对称均匀变形应变应包含径向、轴向和环向 Green-Lagrange 分量");
    NL_CHECK(fabs(result.element_stress[0] -
                      lr * lr * srr / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(srr)) &&
                 fabs(result.element_stress[1] -
                      lz * lz * saz / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(saz)) &&
                 fabs(result.element_stress[2] -
                      lr * lr * sth / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(sth)) &&
                 fabs(result.element_stress[3]) < 1.0e-7,
             "轴对称 Cauchy 应力应满足 F*S*F^T/J 并保留环向分量");
    for (i = 0; i < 9; ++i) {
        radial_sum += result.reactions[i * 3 + 0] * node_radius[i];
        axial_sum += result.reactions[i * 3 + 1] * node_z[i];
    }
    NL_CHECK(fabs(radial_sum - expected_radial) <
                 1.0e-7 * fmax(1.0, fabs(expected_radial)),
             "轴对称径向反力应满足 ΣR_r*r=λr(Srr+Sθθ)V0 虚功恒等式");
    NL_CHECK(fabs(axial_sum - expected_axial) <
                 1.0e-7 * fmax(1.0, fabs(expected_axial)),
             "轴对称轴向反力应满足 ΣR_z*z=λz*Szz*V0 虚功恒等式");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "轴对称均匀大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_2d_axisym_translation.inp", translation_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(5 - 1) * 3 + 0]) < 1.0e-12 &&
                 fabs(result.displacements[(5 - 1) * 3 + 1] - 0.3) <
                     1.0e-12,
             "轴对称均匀轴向刚体平移时自由节点应随刚体平移");
    NL_CHECK(array_max_abs_value(result.element_stress,
                                 6 * result.element_ip_offset[model.element_count]) <
                 1.0e-6 &&
                 array_max_abs_value(result.reactions,
                                     (size_t)model.node_count * 3) < 1.0e-6,
             "轴对称均匀轴向刚体平移应产生零应变、零应力与零反力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性客观性：平面应变 CPE4 和平面应力 CPS4 块绕 z 轴
 * 有限刚体转动应产生零 Green-Lagrange 应变、零 Cauchy 应力与零反力。
 */
static void test_2d_nlgeom_objectivity(void)
{
    const double angle = 0.5;
    const double cosine = cos(angle);
    const double sine = sin(angle);
    static const char *const element_types[4] = {
        "CPE4", "CPS4", "CPE4R", "CPS4R"
    };
    char text[16384];
    char name[128];
    size_t used;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double max_displacement_error;
    int type_index;
    int node;
    int i;
    int j;
    int status;

    for (type_index = 0; type_index < 4; ++type_index) {
        used = 0;
        max_displacement_error = 0.0;
        append_format(text, sizeof(text), &used, "*NODE,NSET=NALL\n");
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                node = j * 3 + i + 1;
                append_format(text, sizeof(text), &used, "%d,%d,%d\n", node,
                              i, j);
            }
        }
        append_format(text, sizeof(text), &used,
                      "*ELEMENT,TYPE=%s,ELSET=E\n"
                      "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
                      "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                      "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                      "*BOUNDARY\n",
                      element_types[type_index]);
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double node_x = (double)i;
                double node_y = (double)j;
                double ux = (cosine - 1.0) * node_x - sine * node_y;
                double uy = sine * node_x + (cosine - 1.0) * node_y;

                node = j * 3 + i + 1;
                if (node == 5) {
                    continue;
                }
                append_format(text, sizeof(text), &used,
                              "%d,1,1,%.12f\n%d,2,2,%.12f\n", node, ux,
                              node, uy);
            }
        }
        append_format(text, sizeof(text), &used,
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n");
        snprintf(name, sizeof(name), "nl_2d_rotation_%s.inp",
                 element_types[type_index]);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double node_x = (double)i;
                double node_y = (double)j;
                double expected_x =
                    (cosine - 1.0) * node_x - sine * node_y;
                double expected_y =
                    sine * node_x + (cosine - 1.0) * node_y;
                double error_x;
                double error_y;

                node = j * 3 + i + 1;
                error_x = fabs(result.displacements[(node - 1) * 3 + 0] -
                               expected_x);
                error_y = fabs(result.displacements[(node - 1) * 3 + 1] -
                               expected_y);
                if (error_x > max_displacement_error) {
                    max_displacement_error = error_x;
                }
                if (error_y > max_displacement_error) {
                    max_displacement_error = error_y;
                }
            }
        }
        NL_CHECK(max_displacement_error < 1.0e-10,
                 "有限刚体转动下全部节点位移应等于 (R-I)X");
        NL_CHECK(array_max_abs_value(
                     result.element_strain,
                     6 * result.element_ip_offset[model.element_count]) <
                     1.0e-10,
                 "有限刚体转动下 Green-Lagrange 应变应为零");
        NL_CHECK(array_max_abs_value(
                     result.element_stress,
                     6 * result.element_ip_offset[model.element_count]) <
                     1.0e-6 &&
                     array_max_abs_value(
                         result.reactions, (size_t)model.node_count * 3) <
                         1.0e-6,
                 "有限刚体转动下应力和反力应为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 调用二维实体单元内部非线性内力/切线接口，检查切线对称性、中心差分
 * 一致性和总拉格朗日能量共轭关系 f·u=2W。
 * name：测试输入文件名；mesh：网格文本；section：截面厚度行文本；
 * u_local：单元局部节点位移；expected_strain：均质变形的 Green-Lagrange
 * 应变六分量；deformation：均质变形的 3x3 变形梯度；volume：参考构型体积
 * （含厚度或 2*pi*r 测度）。
 * 无返回值；检查结果直接累计到测试计数。
 */
static void check_2d_nlgeom_internal_tangent(const char *name,
                                             const char *mesh,
                                             const char *section,
                                             const double *u_local,
                                             const double *expected_strain,
                                             const double deformation[3][3],
                                             double volume)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double f[CCX_MAX_ELEMENT_DOFS];
    double k[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double f_plus[CCX_MAX_ELEMENT_DOFS];
    double f_minus[CCX_MAX_ELEMENT_DOFS];
    double perturbed[CCX_MAX_ELEMENT_DOFS];
    double d_matrix[6][6];
    double stress_second[6];
    double cauchy_green_derivative[6];
    double energy_derivative;
    double lambda;
    double shear;
    double max_stiffness = 0.0;
    double dot = 0.0;
    double step = 1.0e-7;
    CcxSolidPointResult points[27];
    int point_count = 0;
    int dof_count;
    int i;
    int j;
    int status;

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             mesh, section);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case(name, text, &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    cache.symmetrize_tangent = 0;
    dof_count = cache.local_dof_count;
    NL_REQUIRE(dof_count <= CCX_MAX_ELEMENT_DOFS, "二维单元自由度数超限");
    status = nl_solid_internal(&cache, u_local, f, k, points, &point_count,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    {
        const CcxQuadratureRule *rule = ccx_solid_quadrature(cache.element->type);
        NL_CHECK(rule != NULL && point_count == rule->point_count,
                 "二维大变形积分点数量应与积分规则一致");
    }
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = fabs(k[i * dof_count + j]);
            if (value > max_stiffness) {
                max_stiffness = value;
            }
        }
    }
    for (i = 0; i < dof_count; ++i) {
        for (j = i + 1; j < dof_count; ++j) {
            NL_CHECK(fabs(k[i * dof_count + j] -
                          k[j * dof_count + i]) <=
                         1.0e-8 * fmax(1.0, max_stiffness),
                     "二维大变形切线刚度应保持对称");
        }
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local, (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] += step;
        status = nl_solid_internal(&cache, perturbed, f_plus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memcpy(perturbed, u_local, (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = nl_solid_internal(&cache, perturbed, f_minus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double derivative =
                (f_plus[i] - f_minus[i]) / (2.0 * step);
            NL_CHECK(fabs(derivative - k[i * dof_count + j]) <=
                         1.0e-3 * fmax(1.0, max_stiffness),
                     "二维大变形切线应与内力中心差分一致");
        }
    }
    lambda = 1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 0.6));
    shear = 1000.0 / (2.0 * 1.3);
    memset(d_matrix, 0, sizeof(d_matrix));
    d_matrix[0][0] = lambda + 2.0 * shear;
    d_matrix[0][1] = lambda;
    d_matrix[0][2] = lambda;
    d_matrix[1][0] = lambda;
    d_matrix[1][1] = lambda + 2.0 * shear;
    d_matrix[1][2] = lambda;
    d_matrix[2][0] = lambda;
    d_matrix[2][1] = lambda;
    d_matrix[2][2] = lambda + 2.0 * shear;
    d_matrix[3][3] = shear;
    d_matrix[4][4] = shear;
    d_matrix[5][5] = shear;
    for (i = 0; i < 6; ++i) {
        stress_second[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            stress_second[i] += d_matrix[i][j] * expected_strain[j];
        }
    }
    {
        double h_matrix[3][3];
        double dc[3][3];
        int a;
        int b;
        int k;

        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                h_matrix[a][b] = deformation[a][b] - ((a == b) ? 1.0 : 0.0);
            }
        }
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                dc[a][b] = 0.0;
                for (k = 0; k < 3; ++k) {
                    dc[a][b] += h_matrix[k][a] * deformation[k][b] +
                                deformation[k][a] * h_matrix[k][b];
                }
            }
        }
        cauchy_green_derivative[0] = 0.5 * dc[0][0];
        cauchy_green_derivative[1] = 0.5 * dc[1][1];
        cauchy_green_derivative[2] = 0.5 * dc[2][2];
        cauchy_green_derivative[3] = dc[0][1];
        cauchy_green_derivative[4] = dc[0][2];
        cauchy_green_derivative[5] = dc[1][2];
    }
    {
        double deformation_copy[3][3];
        double stress_matrix[3][3];
        double cauchy[3][3];
        double determinant;
        double expected_cauchy[6];
        int point;
        int a;
        int b;
        int c;

        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                deformation_copy[a][b] = deformation[a][b];
            }
        }
        determinant = nl_mat3_det(deformation_copy);
        stress_matrix[0][0] = stress_second[0];
        stress_matrix[1][1] = stress_second[1];
        stress_matrix[2][2] = stress_second[2];
        stress_matrix[0][1] = stress_second[3];
        stress_matrix[1][0] = stress_second[3];
        stress_matrix[0][2] = stress_second[4];
        stress_matrix[2][0] = stress_second[4];
        stress_matrix[1][2] = stress_second[5];
        stress_matrix[2][1] = stress_second[5];
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                cauchy[a][b] = 0.0;
                for (c = 0; c < 3; ++c) {
                    int d;
                    for (d = 0; d < 3; ++d) {
                        cauchy[a][b] += deformation[a][c] *
                                        stress_matrix[c][d] *
                                        deformation[b][d];
                    }
                }
                cauchy[a][b] /= determinant;
            }
        }
        expected_cauchy[0] = cauchy[0][0];
        expected_cauchy[1] = cauchy[1][1];
        expected_cauchy[2] = cauchy[2][2];
        expected_cauchy[3] = cauchy[0][1];
        expected_cauchy[4] = cauchy[0][2];
        expected_cauchy[5] = cauchy[1][2];
        for (point = 0; point < point_count; ++point) {
            for (i = 0; i < 6; ++i) {
                NL_CHECK(fabs(points[point].strain[i] -
                              expected_strain[i]) <=
                             1.0e-9 * fmax(1.0, fabs(expected_strain[i])),
                         "二维大变形积分点 Green-Lagrange 应变应与解析变形一致");
                NL_CHECK(fabs(points[point].stress[i] -
                              expected_cauchy[i]) <=
                             1.0e-9 * fmax(1.0, fabs(expected_cauchy[i])),
                         "二维大变形积分点 Cauchy 应力应为 F*S*F^T/J");
            }
        }
    }
    energy_derivative = 0.0;
    for (i = 0; i < 6; ++i) {
        energy_derivative += stress_second[i] *
                             cauchy_green_derivative[i] * volume;
    }
    for (j = 0; j < dof_count; ++j) {
        dot += f[j] * u_local[j];
    }
    NL_CHECK(fabs(dot - energy_derivative) <=
                 1.0e-7 * fmax(1.0, fabs(energy_derivative)),
             "二维大变形内力虚功 f·u 应等于 StVK 应变能沿比例路径导数");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性单元切线对称、数值切线一致和能量共轭：平面应变
 * CPE4、平面应力 CPS4 与轴对称 CAX4 各取一个含剪切的均质大变形。
 */
static void test_2d_nlgeom_tangent_energy(void)
{
    static const double plane_u[8] = {
        0.0, 0.0, 0.2, 0.0, 0.5, -0.1, 0.3, -0.1
    };
    static const double plane_strain[6] = {
        0.22, -0.05, 0.0, 0.36, 0.0, 0.0
    };
    static const double axisym_u[8] = {
        0.15, 0.1, 0.3, 0.2, 0.3, 0.15, 0.15, 0.05
    };
    static const double axisym_strain[6] = {
        0.16625, -0.04875, 0.16125, 0.095, 0.0, 0.0
    };
    static const double plane_deformation[3][3] = {
        {1.2, 0.3, 0.0}, {0.0, 0.9, 0.0}, {0.0, 0.0, 1.0}
    };
    const double lambda =
        1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 2.0 * 0.3));
    const double shear = 1000.0 / (2.0 * 1.3);
    const double plane_stress_ezz =
        -(lambda / (lambda + 2.0 * shear)) * (0.22 - 0.05);
    const double plane_stress_lz = sqrt(1.0 + 2.0 * plane_stress_ezz);
    const double plane_stress_strain[6] = {
        0.22, -0.05, plane_stress_ezz, 0.36, 0.0, 0.0
    };
    const double plane_stress_deformation[3][3] = {
        {1.2, 0.3, 0.0}, {0.0, 0.9, 0.0}, {0.0, 0.0, plane_stress_lz}
    };
    static const double axisym_deformation[3][3] = {
        {1.15, 0.0, 0.0}, {0.1, 0.95, 0.0}, {0.0, 0.0, 1.15}
    };
    const double pi = 3.14159265358979323846;

    check_2d_nlgeom_internal_tangent("nl_2d_tangent_plane.inp",
                                     nl_2d_meshes[1], "1.\n", plane_u,
                                     plane_strain, plane_deformation, 1.0);
    check_2d_nlgeom_internal_tangent("nl_2d_tangent_cps.inp",
                                     nl_2d_cps_meshes[1], "1.\n", plane_u,
                                     plane_stress_strain,
                                     plane_stress_deformation, 1.0);
    check_2d_nlgeom_internal_tangent("nl_2d_tangent_axisym.inp",
                                     nl_2d_meshes[5], "", axisym_u,
                                     axisym_strain, axisym_deformation,
                                     3.0 * pi);
}

/*
 * 测试二维几何非线性参考构型死载荷与增量控制：压力振幅与 *STEP,INC 联动、
 * *STATIC,DIRECT 固定增量历史，重力与离心体力合力平衡。
 */
static void test_2d_nlgeom_loads_and_increments(void)
{
    char pressure_input[8192];
    char gravity_input[8192];
    char centrifugal_input[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_x;
    double sum_y;
    int status;
    int i;

    snprintf(pressure_input, sizeof(pressure_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n"
             "*STEP,NLGEOM,INC=2\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_pressure_inc.inp", pressure_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[1] - 1.0) < 1.0e-12,
             "*STEP,INC=2 与 *STATIC,DIRECT 应恰好完成两个固定增量");
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 20.0) < 1.0e-5,
             "二维死压力顶边合力应与参考构型 2*p*t 面积积分平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(gravity_input, sizeof(gravity_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_gravity.inp", gravity_input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
             "二维重力总反力应等于参考体积 rho*g*V");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(centrifugal_input, sizeof(centrifugal_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_centrifugal.inp", centrifugal_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_x = 0.0;
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_x += result.reactions[i * 3 + 0];
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                 fabs(sum_y + 0.08) < 1.0e-7,
             "二维离心死载荷总反力应等于 rho*omega^2*∫x dV 的相反数");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应力 CPS4 参考构型死载荷与增量控制：压力振幅与 *STEP,INC 联动、
 * *STATIC,DIRECT 固定增量历史、重力与离心体力合力平衡，以及大压缩下自动
 * 增量回退与线搜索收敛。
 */
static void test_2d_nlgeom_plane_stress_loads_and_increments(void)
{
    char pressure_input[8192];
    char gravity_input[8192];
    char centrifugal_input[8192];
    char compression_input[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_x;
    double sum_y;
    int status;
    int i;

    snprintf(pressure_input, sizeof(pressure_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n"
             "*STEP,NLGEOM,INC=2\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_pressure_inc.inp", pressure_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[1] - 1.0) < 1.0e-12,
             "平面应力 *STEP,INC=2 与 *STATIC,DIRECT 应完成两个固定增量");
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 20.0) < 1.0e-5,
             "平面应力死压力顶边合力应与参考构型 2*p*t 面积积分平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(gravity_input, sizeof(gravity_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_gravity.inp", gravity_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
             "平面应力重力总反力应等于参考体积 rho*g*V");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(centrifugal_input, sizeof(centrifugal_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_centrifugal.inp", centrifugal_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_x = 0.0;
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_x += result.reactions[i * 3 + 0];
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                 fabs(sum_y + 0.08) < 1.0e-7,
             "平面应力离心死载荷总反力应等于 rho*omega^2*∫x dV 的相反数");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(compression_input, sizeof(compression_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,-1.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_large_compression.inp",
                         compression_input, &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count >= 2,
             "平面应力大压缩未在单个增量收敛时应自动回退增量");
    NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) < 1.0e-8,
             "平面应力大压缩最终顶边位移应达到规定值");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应力大压缩回退收敛后残差应满足容差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性结果输出：积分点 Cauchy 应力/Green-Lagrange 应变、
 * 节点外推平均、.dat/.frd 的 U/RF/ROT/NT/S/E 以及 .sta/.cvg 逐增量历史。
 */
static void test_2d_nlgeom_results_output(void)
{
    char input[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,-0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
             "*EL PRINT,ELSET=E\nS,E\n"
             "*NODE FILE\nU,RF,ROT,NT\n"
             "*EL FILE\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_output.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 result.is_nonlinear == 1,
             "二维几何非线性输出算例应完成两个增量并保存历史");
    snprintf(base, sizeof(base), "%s/nl_2d_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path, "forces (fx,fy,fz) for set NALL") &&
                 file_contains(path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "二维几何非线性 DAT 应包含位移、反力、转角、温度、应力和应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "二维几何非线性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "二维几何非线性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "二维几何非线性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应力 CPS4 几何非线性结果输出：积分点 Green-Lagrange 应变含 Ezz、
 * Cauchy 应力 σzz 近似为零、节点外推平均与解析值一致，以及
 * .dat/.frd/.sta/.cvg 的位移、反力、应力、应变和增量历史块。
 */
static void test_2d_nlgeom_plane_stress_results_output(void)
{
    char input[8192];
    char base[1024];
    char path[1100];
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double ezz = -(lambda / (lambda + 2.0 * shear)) * (exx + eyy);
    const double lz = sqrt(1.0 + 2.0 * ezz);
    const double sxx = lambda * (exx + eyy + ezz) + 2.0 * shear * exx;
    const double jacobian = lx * ly * lz;
    const double cauchy_xx = lx * lx * sxx / jacobian;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double nodal_error = 0.0;
    int node;
    int status;

    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
             "*EL PRINT,ELSET=E\nS,E\n"
             "*NODE FILE\nU,RF,ROT,NT\n"
             "*EL FILE\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_output.inp", input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 result.is_nonlinear == 1,
             "平面应力几何非线性输出算例应完成两个增量并保存历史");
    NL_CHECK(fabs(result.element_strain[2] - ezz) < 1.0e-10 &&
                 fabs(result.element_stress[2]) < 1.0e-7,
             "平面应力积分点应变应含解析 Ezz 且 Cauchy σzz 近似为零");
    NL_CHECK(fabs(result.element_stress[0] - cauchy_xx) <
                 1.0e-7 * fmax(1.0, fabs(cauchy_xx)),
             "平面应力积分点 Cauchy 应力应与解析值一致");
    for (node = 0; node < model.node_count; ++node) {
        double difference =
            fabs(result.nodal_strain[node * 6 + 2] - ezz);
        double stress_difference =
            fabs(result.nodal_stress[node * 6 + 2]);

        if (difference > nodal_error) {
            nodal_error = difference;
        }
        if (stress_difference > nodal_error) {
            nodal_error = stress_difference;
        }
        stress_difference =
            fabs(result.nodal_stress[node * 6 + 0] - cauchy_xx);
        if (stress_difference > 1.0e-6 * fmax(1.0, fabs(cauchy_xx))) {
            nodal_error = stress_difference;
        }
    }
    NL_CHECK(nodal_error < 1.0e-7,
             "平面应力节点外推平均的应变与 Cauchy 应力应与解析值一致");
    snprintf(base, sizeof(base), "%s/nl_2d_cps_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path, "forces (fx,fy,fz) for set NALL") &&
                 file_contains(path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "平面应力几何非线性 DAT 应包含位移、反力、应力、应变等块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "平面应力几何非线性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "平面应力几何非线性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "平面应力几何非线性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造轴对称 CAX4 厚壁圆筒几何非线性输入：r∈[1,2]、z∈[0,1]，径向
 * 均分为 radial_count 个单元，轴向单层，内壁受参考构型死压力。
 * buffer、size：输出缓冲区及大小；radial_count：径向单元数；pressure：内压。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_2d_axisym_cylinder_input(char *buffer, size_t size,
                                          int radial_count,
                                          double pressure)
{
    size_t used = 0;
    int iz;
    int ir;
    int element;
    int outer_bottom;
    int outer_top;

    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (iz = 0; iz < 2; ++iz) {
        for (ir = 0; ir <= radial_count; ++ir) {
            int node = iz * (radial_count + 1) + ir + 1;
            double radius = 1.0 + (double)ir / (double)radial_count;
            if (!append_format(buffer, size, &used, "%d,%.10f,%.10f\n",
                               node, radius, (double)iz)) {
                return 0;
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=CAX4,ELSET=E\n")) {
        return 0;
    }
    element = 1;
    for (ir = 0; ir < radial_count; ++ir) {
        int bottom_inner = ir + 1;
        int bottom_outer = ir + 2;
        int top_inner = (radial_count + 1) + ir + 1;
        int top_outer = (radial_count + 1) + ir + 2;

        if (!append_format(buffer, size, &used, "%d,%d,%d,%d,%d\n",
                           element, bottom_inner, bottom_outer, top_outer,
                           top_inner)) {
            return 0;
        }
        ++element;
    }
    outer_bottom = radial_count + 1;
    outer_top = 2 * (radial_count + 1);
    return append_format(
        buffer, size, &used,
        "*ELSET,ELSET=EIN\n1\n"
        "*NSET,NSET=OUTER\n%d,%d\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\nOUTER,1,1\n1,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
        "*DLOAD\nEIN,P4,%.10f\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
        outer_bottom, outer_top, pressure);
}

/*
 * 测试轴对称厚壁圆筒内压大变形网格收敛与轴向反力平衡，并测试平面应变
 * 大压缩下自动增量回退/线搜索路径的收敛性。
 */
static void test_2d_nlgeom_thick_cylinder_and_cutback(void)
{
    static const int radial_counts[3] = {2, 4, 8};
    char text[16384];
    double inner_displacement[3];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < 3; ++i) {
        NL_REQUIRE(build_2d_axisym_cylinder_input(
                       text, sizeof(text), radial_counts[i], 50.0),
                   "构造厚壁圆筒几何非线性输入失败");
        status = run_nl_case("nl_2d_cylinder.inp", text, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        inner_displacement[i] = result.displacements[0];
        NL_CHECK(inner_displacement[i] > 0.03,
                 "厚壁圆筒大变形内压应使内壁产生正径向位移");
        NL_CHECK(fabs(result.reactions[1]) < 1.0e-6,
                 "厚壁圆筒无轴向载荷时固定轴向自由度反力应为零");
        NL_CHECK(result.max_free_residual < 1.0e-4,
                 "厚壁圆筒大变形非线性应满足自由方程残差收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    NL_CHECK(inner_displacement[2] > inner_displacement[1] &&
                 inner_displacement[1] > inner_displacement[0],
             "厚壁圆筒网格加密后内壁径向位移应收敛上升");
    NL_CHECK(fabs(inner_displacement[2] - inner_displacement[1]) <
                 fabs(inner_displacement[1] - inner_displacement[0]),
             "厚壁圆筒网格加密位移差应逐渐减小");

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,-1.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_large_compression.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count >= 2,
             "平面应变大压缩未在单个增量收敛时应自动回退增量");
    NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) < 1.0e-8,
             "平面应变大压缩最终顶边位移应达到规定值");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应变大压缩回退收敛后残差应满足容差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性齐次多点约束：CPE4 条带在 *EQUATION 消元下应满足
 * 线性位移关系并正常收敛；非零指定位移与多点约束组合应明确报错。
 */
static void test_2d_nlgeom_mpc(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*EQUATION\n2\n3,1,1.,2,1,-2.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*CLOAD\n6,2,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const rejected =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*EQUATION\n2\n3,1,1.,2,1,-2.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*BOUNDARY\n6,2,2,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_2d_mpc.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(3 - 1) * 3 + 0] -
                  2.0 * result.displacements[(2 - 1) * 3 + 0]) <
                 1.0e-12,
             "二维多点约束消除后应满足 u3x=2*u2x 关系");
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 1]) > 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "二维多点约束非线性模型应在载荷下收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_2d_mpc_reject.inp", rejected, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "多点约束") != NULL,
             "二维非零指定位移与多点约束组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性轴对称当前半径非正和平面应变变形梯度行列式非正时
 * 通过内部实体接口明确报错。
 */
static void test_2d_nlgeom_geometry_errors(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double u_local[CCX_MAX_ELEMENT_DOFS];
    double f_local[CCX_MAX_ELEMENT_DOFS];
    int a;
    int status;

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             nl_2d_meshes[5]);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("nl_2d_geom_radius.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    memset(u_local, 0, sizeof(u_local));
    for (a = 0; a < cache.node_count; ++a) {
        u_local[a * 2] = -2.0;
    }
    status = nl_solid_internal(&cache, u_local, f_local, NULL, NULL, NULL,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "当前半径") != NULL,
             "轴对称几何非线性当前半径非正应明确报错");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             nl_2d_meshes[1]);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("nl_2d_geom_det.inp", text, &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    memset(u_local, 0, sizeof(u_local));
    u_local[1 * 2] = -1.0;
    u_local[2 * 2] = -1.0;
    status = nl_solid_internal(&cache, u_local, f_local, NULL, NULL, NULL,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "行列式") != NULL,
             "二维几何非线性变形梯度行列式非正应明确报错");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             nl_2d_cps_meshes[1]);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("nl_2d_geom_cps_ezz.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    memset(u_local, 0, sizeof(u_local));
    u_local[1 * 2] = 1.0;
    u_local[2 * 2] = 1.0;
    u_local[2 * 2 + 1] = 1.0;
    u_local[3 * 2 + 1] = 1.0;
    status = nl_solid_internal(&cache, u_local, f_local, NULL, NULL, NULL,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "面外伸长") != NULL,
             "平面应力 StVK 面外伸长非正应明确报错");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             nl_2d_cps_meshes[1]);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("nl_2d_geom_cps_det.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    memset(u_local, 0, sizeof(u_local));
    u_local[1 * 2] = -2.0;
    u_local[2 * 2] = -2.0;
    status = nl_solid_internal(&cache, u_local, f_local, NULL, NULL, NULL,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "行列式") != NULL,
             "平面应力 StVK 变形梯度行列式非正应明确报错");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造轴对称 CAX4R 或 CAX8R 均质变形测试输入：矩形环 r∈[1,2]、z∈[0,1]，
 * 所有节点按 u_r=a*r、u_z=b*z 规定位移，仅保留一个内部节点自由以检验求解。
 * buffer、size：输出缓冲区及大小；element_type：单元类型名；radial_stretch、
 * axial_stretch：径向与轴向伸长。返回值：成功返回 1，类型无效或缓冲区不足
 * 返回 0。
 */
static int build_2d_axisym_patch_input(char *buffer, size_t size,
                                       const char *element_type,
                                       double radial_stretch,
                                       double axial_stretch)
{
    CcxElementType type;
    size_t used = 0;
    double a = radial_stretch - 1.0;
    double b = axial_stretch - 1.0;
    int quadratic;
    int ir;
    int iz;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    quadratic = (type == CCX_ELEMENT_CAX8R);
    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    if (!quadratic) {
        for (iz = 0; iz <= 2; ++iz) {
            for (ir = 0; ir <= 2; ++ir) {
                int node = iz * 3 + ir + 1;
                double r = 1.0 + 0.5 * (double)ir;
                double z = 0.5 * (double)iz;
                if (!append_format(buffer, size, &used,
                                   "%d,%.17g,%.17g\n", node, r, z)) {
                    return 0;
                }
            }
        }
    } else {
        for (ir = 0; ir <= 4; ++ir) {
            if (!append_format(buffer, size, &used, "%d,%.17g,0\n",
                               ir + 1, 1.0 + 0.25 * (double)ir)) {
                return 0;
            }
        }
        for (ir = 0; ir <= 4; ir += 2) {
            if (!append_format(buffer, size, &used, "%d,%.17g,0.5\n",
                               6 + ir / 2, 1.0 + 0.25 * (double)ir)) {
                return 0;
            }
        }
        for (ir = 0; ir <= 4; ++ir) {
            if (!append_format(buffer, size, &used, "%d,%.17g,1\n",
                               9 + ir, 1.0 + 0.25 * (double)ir)) {
                return 0;
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=E\n", element_type)) {
        return 0;
    }
    if (!quadratic) {
        int element = 1;

        for (iz = 0; iz < 2; ++iz) {
            for (ir = 0; ir < 2; ++ir) {
                int n0 = iz * 3 + ir + 1;
                int n1 = iz * 3 + ir + 2;
                int n2 = (iz + 1) * 3 + ir + 2;
                int n3 = (iz + 1) * 3 + ir + 1;

                if (!append_format(buffer, size, &used,
                                   "%d,%d,%d,%d,%d\n", element, n0, n1, n2,
                                   n3)) {
                    return 0;
                }
                ++element;
            }
        }
    } else {
        int element = 1;

        for (ir = 0; ir < 2; ++ir) {
            int bl = 2 * ir + 1;
            int br = 2 * ir + 3;
            int tr = 9 + 2 * ir + 2;
            int tl = 9 + 2 * ir;
            int bm = 2 * ir + 2;
            int rm = 7 + ir;
            int tm = 9 + 2 * ir + 1;
            int lm = 6 + ir;

            if (!append_format(buffer, size, &used,
                               "%d,%d,%d,%d,%d,%d,%d,%d,%d\n", element, bl,
                               br, tr, tl, bm, rm, tm, lm)) {
                return 0;
            }
            ++element;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n*BOUNDARY\n")) {
        return 0;
    }
    if (!quadratic) {
        for (iz = 0; iz <= 2; ++iz) {
            for (ir = 0; ir <= 2; ++ir) {
                int node = iz * 3 + ir + 1;
                double r = 1.0 + 0.5 * (double)ir;
                double z = 0.5 * (double)iz;

                if (ir == 1 && iz == 1) {
                    continue;
                }
                if (!append_format(buffer, size, &used,
                                   "%d,1,1,%.17g\n%d,2,2,%.17g\n", node,
                                   a * r, node, b * z)) {
                    return 0;
                }
            }
        }
    } else {
        for (ir = 0; ir <= 4; ++ir) {
            double r = 1.0 + 0.25 * (double)ir;
            if (!append_format(buffer, size, &used,
                               "%d,1,1,%.17g\n%d,2,2,0\n", ir + 1, a * r,
                               ir + 1)) {
                return 0;
            }
        }
        for (ir = 0; ir <= 4; ir += 2) {
            int node = 6 + ir / 2;
            double r = 1.0 + 0.25 * (double)ir;
            if (node == 7) {
                continue;
            }
            if (!append_format(buffer, size, &used,
                               "%d,1,1,%.17g\n%d,2,2,%.17g\n", node,
                               a * r, node, 0.5 * b)) {
                return 0;
            }
        }
        for (ir = 0; ir <= 4; ++ir) {
            double r = 1.0 + 0.25 * (double)ir;
            if (!append_format(buffer, size, &used,
                               "%d,1,1,%.17g\n%d,2,2,%.17g\n", 9 + ir,
                               a * r, 9 + ir, b)) {
                return 0;
            }
        }
    }
    return append_format(
        buffer, size, &used,
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=E\nS,E\n"
        "*NODE FILE\nU,RF,ROT,NT\n*EL FILE\nS,E\n*END STEP\n");
}

/*
 * 构造轴对称 CAX8R 厚壁圆筒网格输入：r∈[1,2]、z∈[0,1]，径向
 * radial_count 个二次单元、轴向单层，内壁第一单元面 4 受死压力。
 * buffer、size：输出缓冲区及大小；radial_count：径向单元数；pressure：内压。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_2d_axisym_cylinder_cax8_input(char *buffer, size_t size,
                                               int radial_count,
                                               double pressure)
{
    size_t used = 0;
    int ir;
    int element;

    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (ir = 0; ir <= 2 * radial_count; ++ir) {
        double r = 1.0 + (double)ir / (double)(2 * radial_count);

        if (!append_format(buffer, size, &used, "%d,%.17g,0\n",
                           ir + 1, r)) {
            return 0;
        }
    }
    for (ir = 0; ir <= 2 * radial_count; ir += 2) {
        double r = 1.0 + (double)ir / (double)(2 * radial_count);
        int node = 2 * radial_count + 2 + ir / 2;

        if (!append_format(buffer, size, &used, "%d,%.17g,0.5\n", node,
                           r)) {
            return 0;
        }
    }
    for (ir = 0; ir <= 2 * radial_count; ++ir) {
        double r = 1.0 + (double)ir / (double)(2 * radial_count);
        int node = 3 * radial_count + 3 + ir;

        if (!append_format(buffer, size, &used, "%d,%.17g,1\n", node,
                           r)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=CAX8R,ELSET=E\n")) {
        return 0;
    }
    element = 1;
    for (ir = 0; ir < radial_count; ++ir) {
        int bl = 2 * ir + 1;
        int br = 2 * ir + 3;
        int tr = 3 * radial_count + 5 + 2 * ir;
        int tl = 3 * radial_count + 3 + 2 * ir;
        int bm = 2 * ir + 2;
        int rm = 2 * radial_count + 3 + ir;
        int tm = 3 * radial_count + 4 + 2 * ir;
        int lm = 2 * radial_count + 2 + ir;

        if (!append_format(buffer, size, &used,
                           "%d,%d,%d,%d,%d,%d,%d,%d,%d\n", element, bl, br,
                           tr, tl, bm, rm, tm, lm)) {
            return 0;
        }
        ++element;
    }
    if (!append_format(buffer, size, &used, "*ELSET,ELSET=EIN\n1\n"
                       "*NSET,NSET=OUTER\n")) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%d\n%d\n%d\n",
                       2 * radial_count + 1, 3 * radial_count + 2,
                       5 * radial_count + 3)) {
        return 0;
    }
    return append_format(
        buffer, size, &used,
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\nOUTER,1,1\n1,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
        "*DLOAD\nEIN,P4,%.17g\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
        pressure);
}

/*
 * 测试四种二维减缩积分实体 CPS4R/CPE4R/CAX4R/CAX8R 在 *STEP,NLGEOM 下的
 * 正例及小载荷线性一致性：比较几何非线性与线性静力的位移、反力、积分点
 * 应力和 Green-Lagrange 应变，并核对积分点数量（单点 1、CAX8R 为 4）。
 */
static void test_2d_reduced_nlgeom_types(void)
{
    char linear_text[8192];
    char nonlinear_text[8192];
    char load_text[128];
    char name[128];
    static const char *const section_texts[4] = {
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
    };
    static const int expected_points[4] = {1, 1, 1, 4};
    const char *material_text = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    int i;

    for (i = 0; i < 4; ++i) {
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxModel nonlinear_model;
        CcxAnalysisSpec nonlinear_spec;
        CcxStaticResult nonlinear_result;
        CcxError error;
        size_t dof_count;
        size_t stress_count;
        double difference;
        double scale;
        int status;

        snprintf(load_text, sizeof(load_text), "*CLOAD\n%s",
                 nl_2d_reduced_loads[i]);
        NL_REQUIRE(build_2d_nl_case_text(
                       linear_text, sizeof(linear_text),
                       nl_2d_reduced_meshes[i], NULL, NULL, material_text,
                       section_texts[i], nl_2d_reduced_boundaries[i], "",
                       "", "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维减缩线性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_type_%s_linear.inp",
                 nl_2d_reduced_type_names[i]);
        status = run_nl_case(name, linear_text, &linear_model, &linear_spec,
                             &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(build_2d_nl_case_text(
                       nonlinear_text, sizeof(nonlinear_text),
                       nl_2d_reduced_meshes[i], NULL, NULL, material_text,
                       section_texts[i], nl_2d_reduced_boundaries[i], "",
                       ",NLGEOM", "*STATIC\n1.,1.\n", "", load_text,
                       print_text),
                   "构造二维减缩几何非线性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_type_%s_nlgeom.inp",
                 nl_2d_reduced_type_names[i]);
        status = run_nl_case(name, nonlinear_text, &nonlinear_model,
                             &nonlinear_spec, &nonlinear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nonlinear_result.is_nonlinear == 1 &&
                     linear_result.is_nonlinear == 0,
                 "二维减缩单元应分别走非线性与线性静力路径");
        NL_CHECK(linear_result.element_ip_count[0] == expected_points[i] &&
                     nonlinear_result.element_ip_count[0] ==
                         expected_points[i],
                 "二维减缩几何非线性积分点数量应与减缩规则一致");
        NL_CHECK(nonlinear_result.max_free_residual < 1.0e-4,
                 "二维减缩几何非线性小载荷应满足收敛容差");

        dof_count = (size_t)linear_model.node_count * 3;
        stress_count =
            (size_t)linear_result.element_ip_offset[linear_model.element_count] *
            6;
        scale = fmax(array_max_abs_value(linear_result.displacements, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.displacements, nonlinear_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维减缩几何非线性位移应与线性静力一致");
        scale = fmax(array_max_abs_value(linear_result.reactions, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, nonlinear_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维减缩几何非线性反力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_stress, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_stress, nonlinear_result.element_stress,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维减缩几何非线性应力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_strain, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_strain, nonlinear_result.element_strain,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维减缩几何非线性应变应与线性静力一致");

        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&nonlinear_result);
        ccx_analysis_spec_free(&nonlinear_spec);
        ccx_model_free(&nonlinear_model);
    }
}

/*
 * 测试二维减缩几何非线性沙漏稳定：线性/非线性零位移切线一致、切线对称与
 * 中心差分一致、沙漏刚度对刚体/常应变零作用、纯沙漏模态正稳定力、
 * CAX4R 环向项、畸变网格非均匀加载收敛，以及含沙漏激发的线性/非线性
 * 小载荷路径一致。
 */
static void test_2d_reduced_nlgeom_hourglass(void)
{
    static const char *const names[4] = {
        "nl_2d_red_zt_cps4r.inp", "nl_2d_red_zt_cpe4r.inp",
        "nl_2d_red_zt_cax4r.inp", "nl_2d_red_zt_cax8r.inp"
    };
    static const double plane_u[8] = {
        0.02, -0.01, 0.12, 0.03, 0.08, 0.10, -0.03, 0.05
    };
    static const double axisym_u[8] = {
        0.03, 0.0, 0.10, 0.01, 0.12, 0.08, 0.04, 0.06
    };
    static const double cax8r_u[16] = {
        0.0, 0.0, 0.04, -0.005, 0.065, 0.055, 0.015, 0.06,
        0.02, -0.00375, 0.0525, 0.025, 0.04, 0.05625, 0.0075, 0.03
    };
    static const char *const distorted_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1.2,0.08\n3,0.92,1.12\n4,-0.06,0.9\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
        "*NSET,NSET=RIGHT\n2,3\n";
    static const char *const hg_element_types[3] = {
        "CPS4R", "CPE4R", "CAX4R"
    };
    static const char *const hg_boundaries[3] = {
        "1,1,1\n4,1,1\n1,2,2\n2,2,2\n",
        "1,1,1\n4,1,1\n1,2,2\n2,2,2\n",
        "1,2,2\n2,2,2\n"
    };
    static const char *const hg_step_extras[3] = {
        "*BOUNDARY\n2,1,1,1.e-5\n3,1,1,1.e-5\n",
        "*BOUNDARY\n2,1,1,1.e-5\n3,1,1,1.e-5\n",
        "*BOUNDARY\n3,2,2,1.e-5\n4,2,2,1.e-5\n"
    };
    static const char *const hg_loads[3] = {
        "*CLOAD\n3,2,1.\n4,2,-1.\n",
        "*CLOAD\n3,2,1.\n4,2,-1.\n",
        "*CLOAD\n3,1,1.\n4,1,-1.\n"
    };
    static const char *const hg_sections[3] = {
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
    };
    const char *material_text = "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < 4; ++i) {
        check_2d_reduced_zero_tangent(names[i], nl_2d_reduced_meshes[i],
                                      nl_2d_reduced_sections[i]);
    }
    check_2d_reduced_tangent("nl_2d_red_tan_cps4r.inp",
                             nl_2d_reduced_meshes[0], "1.\n", plane_u, 8);
    check_2d_reduced_tangent("nl_2d_red_tan_cpe4r.inp",
                             nl_2d_reduced_meshes[1], "1.\n", plane_u, 8);
    check_2d_reduced_tangent("nl_2d_red_tan_cax4r.inp",
                             nl_2d_reduced_meshes[2], "", axisym_u, 8);
    check_2d_reduced_tangent("nl_2d_red_tan_cax8r.inp",
                             nl_2d_reduced_meshes[3], "", cax8r_u, 16);
    check_2d_reduced_hourglass_force("nl_2d_red_hg_cps4r.inp",
                                     nl_2d_reduced_meshes[0], "1.\n", 0);
    check_2d_reduced_hourglass_force("nl_2d_red_hg_cpe4r.inp",
                                     nl_2d_reduced_meshes[1], "1.\n", 0);
    check_2d_reduced_hourglass_force("nl_2d_red_hg_cax4r.inp",
                                     nl_2d_reduced_meshes[2], "", 1);

    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), distorted_mesh, NULL, NULL,
                   material_text, "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n0.1,1.,0.1,0.1\n",
                   "*BOUNDARY\nRIGHT,1,1,0.02\n",
                   "*CLOAD\n3,2,50.\n",
                   "*NODE PRINT,NSET=NALL\nU,RF\n"
                   "*EL PRINT,ELSET=EALL\nS,E\n"),
               "构造畸变减缩几何非线性输入失败");
    status = run_nl_case("nl_2d_red_distorted.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.element_ip_count[0] == 1 &&
                 result.max_free_residual < 1.0e-5,
             "畸变减缩网格非均匀大变形应使用单点积分并满足收敛容差");
    {
        double sum_x = 0.0;
        double sum_y = 0.0;
        int node;

        for (node = 0; node < model.node_count; ++node) {
            sum_x += result.reactions[node * 3];
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_x) < 1.0e-4 && fabs(sum_y + 50.0) < 1.0e-4,
                 "畸变减缩网格反力应与外载平衡");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < 3; ++i) {
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxModel nonlinear_model;
        CcxAnalysisSpec nonlinear_spec;
        CcxStaticResult nonlinear_result;
        char linear_text[8192];
        char nonlinear_text[8192];
        char name[128];
        size_t dof_count;
        double difference;
        double scale;

        NL_REQUIRE(build_2d_nl_case_text(
                       linear_text, sizeof(linear_text),
                       nl_2d_reduced_meshes[i], NULL, NULL,
                       material_text, hg_sections[i], hg_boundaries[i], "",
                       "", "*STATIC,DIRECT\n1.,1.,1.,1.\n",
                       hg_step_extras[i], hg_loads[i],
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩沙漏线性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hg_lin_%s.inp",
                 hg_element_types[i]);
        status = run_nl_case(name, linear_text, &linear_model,
                             &linear_spec, &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(build_2d_nl_case_text(
                       nonlinear_text, sizeof(nonlinear_text),
                       nl_2d_reduced_meshes[i], NULL, NULL,
                       material_text, hg_sections[i], hg_boundaries[i], "",
                       ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.,1.\n",
                       hg_step_extras[i], hg_loads[i],
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩沙漏几何非线性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hg_nl_%s.inp",
                 hg_element_types[i]);
        status = run_nl_case(name, nonlinear_text, &nonlinear_model,
                             &nonlinear_spec, &nonlinear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nonlinear_result.is_nonlinear == 1 &&
                     nonlinear_result.max_free_residual < 1.0e-5,
                 "减缩沙漏几何非线性小载荷应满足收敛容差");
        dof_count = (size_t)linear_model.node_count * 3;
        scale = fmax(array_max_abs_value(linear_result.displacements,
                                         dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.displacements, nonlinear_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-4 * scale + 1.0e-12,
                 "含沙漏激发的线性与几何非线性小载荷位移应一致");
        scale = fmax(array_max_abs_value(linear_result.reactions, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, nonlinear_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-4 * scale + 1.0e-12,
                 "含沙漏激发的线性与几何非线性小载荷反力应一致");
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&nonlinear_result);
        ccx_analysis_spec_free(&nonlinear_spec);
        ccx_model_free(&nonlinear_model);
    }
}

/*
 * 测试二维减缩几何非线性解析解：CPE4R 平面应变双轴/单轴 StVK、CPS4R
 * 平面应力双轴/单轴 StVK（Szz=0 确定 Ezz 与 λz），以及 CAX4R/CAX8R
 * 轴对称均匀拉伸的 Green-Lagrange 应变、Cauchy 应力与反力虚功恒等式。
 */
static void test_2d_reduced_nlgeom_analytical(void)
{
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double d11 = lambda + 2.0 * shear;
    const double d12 = lambda;
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double sxx = d11 * exx + d12 * eyy;
    const double syy = d12 * exx + d11 * eyy;
    const double szz = d12 * (exx + eyy);
    const double jacobian = lx * ly;
    const double plane_pose_ezz =
        -(lambda / (lambda + 2.0 * shear)) * (exx + eyy);
    const double plane_pose_lz = sqrt(1.0 + 2.0 * plane_pose_ezz);
    const double plane_pose_jacobian = lx * ly * plane_pose_lz;
    const double plane_pose_sxx_skew =
        lambda * (exx + eyy + plane_pose_ezz) + 2.0 * shear * exx;
    const double plane_pose_syy_skew =
        lambda * (exx + eyy + plane_pose_ezz) + 2.0 * shear * eyy;
    const double uniaxial_eyy = 0.105;
    const double uniaxial_exx = -(poisson / (1.0 - poisson)) * uniaxial_eyy;
    const double uniaxial_lx = sqrt(1.0 + 2.0 * uniaxial_exx);
    const double uniaxial_syy = d12 * uniaxial_exx + d11 * uniaxial_eyy;
    const double uniaxial_szz = d12 * (uniaxial_exx + uniaxial_eyy);
    const double uniaxial_jacobian = uniaxial_lx * 1.1;
    const double cps_uniaxial_eyy = 0.105;
    const double cps_uniaxial_exx = -poisson * cps_uniaxial_eyy;
    const double cps_uniaxial_ezz = cps_uniaxial_exx;
    const double cps_uniaxial_lx = sqrt(1.0 + 2.0 * cps_uniaxial_exx);
    const double cps_uniaxial_ly = sqrt(1.0 + 2.0 * cps_uniaxial_eyy);
    const double cps_uniaxial_lz = sqrt(1.0 + 2.0 * cps_uniaxial_ezz);
    const double cps_uniaxial_syy = young * cps_uniaxial_eyy;
    const double cps_uniaxial_jacobian =
        cps_uniaxial_lx * cps_uniaxial_ly * cps_uniaxial_lz;
    const double pi = 3.14159265358979323846;
    const double lr = 1.1;
    const double lz = 1.05;
    const double err = 0.5 * (lr * lr - 1.0);
    const double ezz = 0.5 * (lz * lz - 1.0);
    const double asrr = d11 * err + d12 * ezz + d12 * err;
    const double asaz = d12 * err + d11 * ezz + d12 * err;
    const double asth = d12 * err + d12 * ezz + d11 * err;
    const double ajacobian = lr * lr * lz;
    const double volume0 = 3.0 * pi;
    const double expected_radial = lr * (asrr + asth) * volume0;
    const double expected_axial = lz * asaz * volume0;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    const char *material_text = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
    const char *section_text = "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n";
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    char cpe4r_mesh[4096];
    char cps4r_mesh[4096];
    char text[16384];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    int status;
    int i;

    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");

    /* CPE4R 平面应变双轴。 */
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cpe4r_mesh, NULL, NULL,
                   material_text, section_text, "LEFT,1,1\nBOT,2,2\n", "",
                   ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n", "",
                   print_text),
               "构造 CPE4R 双轴输入失败");
    status = run_nl_case("nl_2d_cpe4r_biaxial.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-10,
             "CPE4R 双轴 Green-Lagrange 应变应与解析解一致");
    NL_CHECK(fabs(result.element_stress[0] - lx * lx * sxx / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(sxx / jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * syy / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(syy / jacobian)) &&
                 fabs(result.element_stress[2] - szz / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(szz / jacobian)),
             "CPE4R 双轴 Cauchy 应力应与解析变换一致");
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lx * sxx * 2.0;
    NL_CHECK(fabs(sum_right - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴右边界反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴左边界反力应与右边界平衡");
    expected = ly * syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴顶边反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-7,
             "CPE4R 双轴大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPE4R 平面应变单轴横向自由。 */
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cpe4r_mesh, NULL, NULL,
                   material_text, section_text, "LEFT,1,1\nBOT,2,2\n", "",
                   ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,0.2\n", "", print_text),
               "构造 CPE4R 单轴输入失败");
    status = run_nl_case("nl_2d_cpe4r_uniaxial.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (uniaxial_lx - 1.0) * 2.0) < 1.0e-7,
             "CPE4R 单轴横向自由伸缩位移应与解析 λx 一致");
    NL_CHECK(fabs(result.element_strain[0] - uniaxial_exx) < 1.0e-9 &&
                 fabs(result.element_strain[1] - uniaxial_eyy) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12,
             "CPE4R 单轴 Green-Lagrange 应变应与解析解一致");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-6 &&
                 fabs(result.element_stress[1] -
                      1.1 * 1.1 * uniaxial_syy / uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_syy / uniaxial_jacobian)) &&
                 fabs(result.element_stress[2] -
                      uniaxial_szz / uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_szz / uniaxial_jacobian)),
             "CPE4R 单轴 Sxx=0 与 Cauchy 应力应满足解析变换");
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-6,
             "CPE4R 单轴自由侧边 x 反力应为零");
    expected = 1.1 * uniaxial_syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 单轴顶边反力应等于 λy*Syy*W*t");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPS4R 平面应力双轴。 */
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cps4r_mesh, NULL, NULL,
                   material_text, section_text, "LEFT,1,1\nBOT,2,2\n", "",
                   ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n", "",
                   print_text),
               "构造 CPS4R 双轴输入失败");
    status = run_nl_case("nl_2d_cps4r_biaxial.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2] - plane_pose_ezz) < 1.0e-10 &&
                 fabs(result.element_strain[3]) < 1.0e-10,
             "CPS4R 双轴 Green-Lagrange 应变应含 Szz=0 确定的 Ezz");
    NL_CHECK(fabs(result.element_stress[0] -
                  lx * lx * plane_pose_sxx_skew / plane_pose_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(plane_pose_sxx_skew /
                                        plane_pose_jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * plane_pose_syy_skew / plane_pose_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(plane_pose_syy_skew /
                                        plane_pose_jacobian)) &&
                 fabs(result.element_stress[2]) < 1.0e-6,
             "CPS4R 双轴 Cauchy 应力应满足 F*S*F^T/J 且 σzz 近似为零");
    NL_CHECK(fabs(1.0 + 2.0 * plane_pose_ezz - plane_pose_lz * plane_pose_lz) <
                     1.0e-14 &&
                 plane_pose_lz > 0.0,
             "CPS4R 厚度伸长应满足 λz=sqrt(1+2*Ezz)");
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lx * plane_pose_sxx_skew * 2.0;
    NL_CHECK(fabs(sum_right - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPS4R 双轴右边界反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPS4R 双轴左边界反力应与右边界平衡");
    expected = ly * plane_pose_syy_skew * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPS4R 双轴顶边反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-7,
             "CPS4R 双轴大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPS4R 平面应力单轴横向自由。 */
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cps4r_mesh, NULL, NULL,
                   material_text, section_text, "LEFT,1,1\nBOT,2,2\n", "",
                   ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,0.2\n", "", print_text),
               "构造 CPS4R 单轴输入失败");
    status = run_nl_case("nl_2d_cps4r_uniaxial.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (cps_uniaxial_lx - 1.0) * 2.0) < 1.0e-7,
             "CPS4R 单轴横向自由收缩位移应与解析 λx 一致");
    NL_CHECK(fabs(result.element_strain[0] - cps_uniaxial_exx) < 1.0e-9 &&
                 fabs(result.element_strain[1] - cps_uniaxial_eyy) < 1.0e-9 &&
                 fabs(result.element_strain[2] - cps_uniaxial_ezz) < 1.0e-9,
             "CPS4R 单轴 Ezz=Exx=-ν*Eyy 的 Green-Lagrange 应变应一致");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-6 &&
                 fabs(result.element_stress[1] -
                      cps_uniaxial_ly * cps_uniaxial_ly *
                          cps_uniaxial_syy / cps_uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(cps_uniaxial_syy /
                                        cps_uniaxial_jacobian)) &&
                 fabs(result.element_stress[2]) < 1.0e-6,
             "CPS4R 单轴 Sxx=Szz=0 与 Cauchy 应力应满足解析变换");
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-6,
             "CPS4R 单轴自由侧边 x 反力应为零");
    expected = cps_uniaxial_ly * cps_uniaxial_syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPS4R 单轴顶边反力应等于 λy*Syy*W*t");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CAX4R 与 CAX8R 轴对称均匀拉伸解析。 */
    for (i = 0; i < 2; ++i) {
        const char *element_type = (i == 0) ? "CAX4R" : "CAX8R";
        int free_node = (i == 0) ? 5 : 7;
        int node_count = (i == 0) ? 9 : 13;
        double radial_sum = 0.0;
        double axial_sum = 0.0;
        int node;

        NL_REQUIRE(build_2d_axisym_patch_input(text, sizeof(text),
                                               element_type, lr, lz),
                   "构造轴对称减缩均匀拉伸输入失败");
        snprintf(name, sizeof(name), "nl_2d_%s_patch.inp", element_type);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.displacements[(free_node - 1) * 3 + 0] -
                      0.1 * 1.5) < 1.0e-9 &&
                     fabs(result.displacements[(free_node - 1) * 3 + 1] -
                          0.05 * 0.5) < 1.0e-9,
                 "轴对称减缩均匀变形内部节点位移应与 u_r=a*r、u_z=b*z 一致");
        NL_CHECK(fabs(result.element_strain[0] - err) < 1.0e-10 &&
                     fabs(result.element_strain[1] - ezz) < 1.0e-10 &&
                     fabs(result.element_strain[2] - err) < 1.0e-10 &&
                     fabs(result.element_strain[3]) < 1.0e-10,
                 "轴对称减缩均匀变形应变应包含径向、轴向和环向分量");
        NL_CHECK(fabs(result.element_stress[0] -
                      lr * lr * asrr / ajacobian) <
                         1.0e-7 * fmax(1.0, fabs(asrr)) &&
                     fabs(result.element_stress[1] -
                          lz * lz * asaz / ajacobian) <
                         1.0e-7 * fmax(1.0, fabs(asaz)) &&
                     fabs(result.element_stress[2] -
                          lr * lr * asth / ajacobian) <
                         1.0e-7 * fmax(1.0, fabs(asth)) &&
                     fabs(result.element_stress[3]) < 1.0e-6,
                 "轴对称减缩 Cauchy 应力应满足 F*S*F^T/J 并保留环向分量");
        for (node = 0; node < node_count; ++node) {
            double r;
            double z;

            if (i == 0) {
                r = 1.0 + 0.5 * (double)(node % 3);
                z = 0.5 * (double)(node / 3);
            } else if (node < 5) {
                r = 1.0 + 0.25 * (double)node;
                z = 0.0;
            } else if (node < 8) {
                r = 1.0 + 0.5 * (double)(node - 5);
                z = 0.5;
            } else {
                r = 1.0 + 0.25 * (double)(node - 8);
                z = 1.0;
            }
            radial_sum += result.reactions[node * 3] * r;
            axial_sum += result.reactions[node * 3 + 1] * z;
        }
        NL_CHECK(fabs(radial_sum - expected_radial) <
                     1.0e-7 * fmax(1.0, fabs(expected_radial)),
                 "轴对称减缩径向反力应满足 ΣR_r*r=λr(Srr+Sθθ)V0 虚功恒等式");
        NL_CHECK(fabs(axial_sum - expected_axial) <
                     1.0e-7 * fmax(1.0, fabs(expected_axial)),
                 "轴对称减缩轴向反力应满足 ΣR_z*z=λz*Szz*V0 虚功恒等式");
        NL_CHECK(result.max_free_residual < 1.0e-7,
                 "轴对称减缩均匀大变形自由方程残差应收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维减缩几何非线性载荷与增量控制：CPS4R/CPE4R 压力振幅与
 * *STEP,INC=2、*STATIC,DIRECT 固定增量、重力与离心死载荷平衡、大压缩
 * 自动增量回退，以及 CPE4R 条带的齐次多点约束。
 */
static void test_2d_reduced_nlgeom_loads_increments(void)
{
    static const char *const mpc_base =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,5,4\n2,2,3,6,5\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*EQUATION\n2\n3,1,1.,2,1,-2.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n6,2,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    char cps4r_mesh[4096];
    char cpe4r_mesh[4096];
    char text[16384];
    char name[128];
    const char *block_meshes[2];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");
    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    block_meshes[0] = cps4r_mesh;
    block_meshes[1] = cpe4r_mesh;

    for (i = 0; i < 2; ++i) {
        double sum_y = 0.0;
        int node;

        NL_REQUIRE(build_2d_nl_case_text(
                       text, sizeof(text), block_meshes[i], NULL, NULL,
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n",
                       "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n",
                       ",NLGEOM,INC=2",
                       "*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n", "",
                       "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"
                       "*EL PRINT,ELSET=E\nS,E\n"),
                   "构造减缩压力振幅输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_pressure_%d.inp", i);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 && result.increment_count == 2 &&
                     result.history_count == 2 &&
                     fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                     fabs(result.history_times[1] - 1.0) < 1.0e-12,
                 "减缩 *STEP,INC=2 与 *STATIC,DIRECT 应完成两个固定增量");
        NL_CHECK(result.element_ip_count[0] == 1,
                 "减缩块体单元应保持单点积分输出");
        for (node = 0; node < model.node_count; ++node) {
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_y - 20.0) < 1.0e-5,
                 "减缩二维死压力顶边合力应与参考构型 2*p*t 平衡");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        sum_y = 0.0;
        NL_REQUIRE(build_2d_nl_case_text(
                       text, sizeof(text), block_meshes[i], NULL, NULL,
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n",
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n", "",
                       "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩重力输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_gravity_%d.inp", i);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < model.node_count; ++node) {
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
                 "减缩二维重力总反力应等于参考体积 rho*g*V");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        {
            double sum_x = 0.0;

            sum_y = 0.0;
            NL_REQUIRE(build_2d_nl_case_text(
                           text, sizeof(text), block_meshes[i], NULL, NULL,
                           "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                           "*DENSITY\n2.\n",
                           "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                           "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                           "*STATIC\n", "",
                           "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n",
                           "*NODE PRINT,NSET=NALL\nU,RF\n"),
                       "构造减缩离心输入失败");
            snprintf(name, sizeof(name), "nl_2d_red_centrifugal_%d.inp",
                     i);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            for (node = 0; node < model.node_count; ++node) {
                sum_x += result.reactions[node * 3];
                sum_y += result.reactions[node * 3 + 1];
            }
            NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                         fabs(sum_y + 0.08) < 1.0e-7,
                     "减缩二维离心死载荷总反力应等于 rho*omega^2*∫x dV 的"
                     "相反数");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cps4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,-1.2\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF\n"),
               "构造 CPS4R 大压缩输入失败");
    status = run_nl_case("nl_2d_cps4r_large_compression.inp", text, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count >= 2,
             "CPS4R 大压缩未在单个增量收敛时应自动回退增量");
    NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) < 1.0e-8,
             "CPS4R 大压缩最终顶边位移应达到规定值");
    NL_CHECK(result.max_free_residual < 1.0e-7,
             "CPS4R 大压缩回退收敛后残差应满足容差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(replace_substring_copy(text, sizeof(text), mpc_base, "CPE4",
                                      "CPE4R"),
               "替换 CPE4R 多点约束输入失败");
    status = run_nl_case("nl_2d_cpe4r_mpc.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(3 - 1) * 3] -
                  2.0 * result.displacements[(2 - 1) * 3]) < 1.0e-12,
             "CPE4R 多点约束消除后应满足 u3x=2*u2x 关系");
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 1]) > 1.0e-8 &&
                 result.max_free_residual < 1.0e-7,
             "CPE4R 多点约束非线性模型应在载荷下收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试轴对称减缩单元 CAX4R/CAX8R 厚壁圆筒大变形内压：与同网格完全积分
 * CAX4/CAX8 对比内壁径向位移，核对积分点数量、轴向反力与残差收敛。
 */
static void test_2d_reduced_nlgeom_cylinder(void)
{
    const int radial_count = 4;
    const double pressure = 50.0;
    char base_text[16384];
    char text[16384];
    double inner_full[2];
    double inner_reduced[2];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int group;

    for (group = 0; group < 2; ++group) {
        NL_REQUIRE(build_2d_axisym_cylinder_input(
                       base_text, sizeof(base_text), radial_count, pressure),
                   "构造厚壁圆筒输入失败");
        if (group == 0) {
            if (!replace_substring_copy(text, sizeof(text), base_text,
                                        "TYPE=CAX4,", "TYPE=CAX4R,")) {
                NL_REQUIRE(0, "替换 CAX4R 圆筒类型失败");
            }
            status = run_nl_case("nl_2d_cax4r_cylinder.inp", text, &model,
                                 &spec, &result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(result.is_nonlinear == 1 &&
                         result.element_ip_count[0] == 1 &&
                         result.max_free_residual < 1.0e-4,
                     "CAX4R 厚壁圆筒应使用单点积分并收敛");
            NL_CHECK(result.displacements[0] > 0.03 &&
                         fabs(result.reactions[1]) < 1.0e-4,
                     "CAX4R 厚壁圆筒内压应产生正径向位移且轴向反力为零");
            inner_reduced[group] = result.displacements[0];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);

            status = run_nl_case("nl_2d_cax4_cylinder_ref.inp", base_text,
                                 &model, &spec, &result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            inner_full[group] = result.displacements[0];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        } else {
            NL_REQUIRE(build_2d_axisym_cylinder_cax8_input(
                           base_text, sizeof(base_text), radial_count,
                           pressure),
                       "构造 CAX8R 厚壁圆筒输入失败");
            status = run_nl_case("nl_2d_cax8r_cylinder.inp", base_text,
                                 &model,
                                 &spec, &result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(result.is_nonlinear == 1 &&
                         result.element_ip_count[0] == 4 &&
                         result.max_free_residual < 1.0e-4,
                     "CAX8R 厚壁圆筒应使用 2x2 四点积分并收敛");
            NL_CHECK(result.displacements[0] > 0.03 &&
                         fabs(result.reactions[1]) < 1.0e-4,
                     "CAX8R 厚壁圆筒内压应产生正径向位移且轴向反力为零");
            inner_reduced[group] = result.displacements[0];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);

            if (!replace_substring_copy(text, sizeof(text), base_text,
                                        "TYPE=CAX8R,", "TYPE=CAX8,")) {
                NL_REQUIRE(0, "替换 CAX8 圆筒类型失败");
            }
            status = run_nl_case("nl_2d_cax8_cylinder_ref.inp", text,
                                 &model, &spec, &result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            inner_full[group] = result.displacements[0];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        NL_CHECK(fabs(inner_reduced[group] - inner_full[group]) <=
                     5.0e-2 * fmax(1.0, fabs(inner_full[group])),
                 "减缩轴对称厚壁圆筒内壁位移应与完全积分结果一致");
    }
}

/*
 * 测试二维减缩几何非线性结果输出：CPE4R 单点 Green-Lagrange/Cauchy 与
 * 常值外推、CAX8R 四点均匀场与双线性外推、.dat/.frd/.sta/.cvg 输出块。
 */
static void test_2d_reduced_nlgeom_results_output(void)
{
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double sxx = lambda * (exx + eyy) + 2.0 * shear * exx;
    const double syy = lambda * (exx + eyy) + 2.0 * shear * eyy;
    const double szz = lambda * (exx + eyy);
    const double jacobian = lx * ly;
    const double lr = 1.1;
    const double lz = 1.05;
    const double err = 0.5 * (lr * lr - 1.0);
    const double ezz = 0.5 * (lz * lz - 1.0);
    char cpe4r_mesh[4096];
    char text[16384];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double max_difference;
    int status;
    int node;
    int component;
    int i;

    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cpe4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n",
                   "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
                   "*EL PRINT,ELSET=E\nS,E\n"
                   "*NODE FILE\nU,RF,ROT,NT\n*EL FILE\nS,E\n"),
               "构造 CPE4R 结果输出输入失败");
    status = run_nl_case("nl_2d_cpe4r_output.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count == 2 &&
                 result.history_count == 2,
             "CPE4R 输出算例应完成两个增量并保存历史");
    NL_CHECK(result.element_ip_count[0] == 1,
             "CPE4R 输出应保持单点积分结果");
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-10,
             "CPE4R 积分点 Green-Lagrange 应变应与解析值一致");
    NL_CHECK(fabs(result.element_stress[0] - lx * lx * sxx / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(sxx / jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * syy / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(syy / jacobian)) &&
                 fabs(result.element_stress[2] - szz / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(szz / jacobian)),
             "CPE4R 积分点 Cauchy 应力应与解析值一致");
    max_difference = 0.0;
    for (node = 0; node < model.node_count; ++node) {
        for (component = 0; component < 6; ++component) {
            max_difference =
                fmax(max_difference,
                     fabs(result.nodal_strain[node * 6 + component] -
                          result.element_strain[component]));
            max_difference =
                fmax(max_difference,
                     fabs(result.nodal_stress[node * 6 + component] -
                          result.element_stress[component]));
        }
    }
    NL_CHECK(max_difference < 1.0e-7,
             "单点减缩结果常值外推后节点应力应变应与积分点一致");
    snprintf(base, sizeof(base), "%s/nl_2d_cpe4r_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path, "forces (fx,fy,fz) for set NALL") &&
                 file_contains(path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "CPE4R 几何非线性 DAT 应包含位移、反力、转角、温度和应力应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "CPE4R 几何非线性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/"
             "TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "CPE4R 几何非线性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "CPE4R 几何非线性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CAX8R 均匀轴对称拉伸：四点积分与双线性外推。 */
    NL_REQUIRE(build_2d_axisym_patch_input(
                   text, sizeof(text), "CAX8R", lr, lz),
               "构造 CAX8R 结果输出输入失败");
    status = run_nl_case("nl_2d_cax8r_output.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.element_ip_count[0] == 4,
             "CAX8R 输出应保持 2x2 四点积分结果");
    for (i = 0; i < 4; ++i) {
        int offset = (int)result.element_ip_offset[0] + i;
        double strain_values[6];
        int c;

        for (c = 0; c < 6; ++c) {
            strain_values[c] = result.element_strain[(size_t)offset * 6 + c];
        }
        NL_CHECK(fabs(strain_values[0] - err) < 1.0e-10 &&
                     fabs(strain_values[1] - ezz) < 1.0e-10 &&
                     fabs(strain_values[2] - err) < 1.0e-10 &&
                     fabs(strain_values[3]) < 1.0e-10,
                 "CAX8R 四点积分 Green-Lagrange 应变应均为均匀解析值");
    }
    max_difference = 0.0;
    for (node = 0; node < model.node_count; ++node) {
        max_difference =
            fmax(max_difference,
                 fabs(result.nodal_strain[node * 6] - err));
        max_difference =
            fmax(max_difference,
                 fabs(result.nodal_strain[node * 6 + 1] - ezz));
        max_difference =
            fmax(max_difference,
                 fabs(result.nodal_strain[node * 6 + 2] - err));
    }
    NL_CHECK(max_difference < 1.0e-8,
             "CAX8R 四点双线性外推在均匀场下应还原节点应变");
    snprintf(base, sizeof(base), "%s/nl_2d_cax8r_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "CAX8R 几何非线性 DAT 应写出积分点应力应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "CAX8R 几何非线性 FRD 应写出位移和应力应变块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "CAX8R 几何非线性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "CAX8R 几何非线性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CAX8R 单点非均匀二次径向位移的直接双线性外推验证。 */
    {
        static const double node_radius[8] = {
            1.0, 2.0, 2.0, 1.0, 1.5, 2.0, 1.5, 1.0
        };
        const double amplitude = 1.0e-6;
        CcxNlElementCache cache;
        CcxSolidPointResult points[4];
        double u_local[16];
        double f_local[16];
        double point_values[4 * 6];
        double nodal_strain[8 * 6];
        int point_count = 0;

        snprintf(text, sizeof(text),
                 "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
                 "*BOUNDARY\n1,2,2\n"
                 "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                 nl_2d_reduced_meshes[3]);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_nl_case("nl_2d_cax8r_extrapolation.inp", text,
                               &model, &spec, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        status = nl_build_element_cache(&model, 0, &cache, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        cache.small_strain = 0;
        for (i = 0; i < 8; ++i) {
            u_local[i * 2] =
                amplitude * node_radius[i] * node_radius[i];
            u_local[i * 2 + 1] = 0.0;
        }
        status = nl_solid_internal(&cache, u_local, f_local, NULL, points,
                                   &point_count, NULL, NULL, NULL, NULL,
                                   0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(point_count == 4,
                 "CAX8R 2x2 减缩积分应返回四个积分点结果");
        for (i = 0; i < point_count; ++i) {
            for (component = 0; component < 6; ++component) {
                point_values[i * 6 + component] = points[i].strain[component];
            }
        }
        status = ccx_solid_extrapolate_to_nodes(
            &cache.solid, point_values, point_count, nodal_strain, 6, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < 8; ++node) {
            double r = node_radius[node];
            double expected_radial = 2.0 * amplitude * r;
            double expected_hoop = amplitude * r;

            NL_CHECK(fabs(nodal_strain[node * 6] - expected_radial) <
                         1.0e-9,
                     "CAX8R 四点外推节点径向应变应还原线性径向场");
            NL_CHECK(fabs(nodal_strain[node * 6 + 2] - expected_hoop) <
                         1.0e-9,
                     "CAX8R 四点外推节点环向应变应还原线性环向场");
            NL_CHECK(fabs(nodal_strain[node * 6 + 1]) < 1.0e-9 &&
                         fabs(nodal_strain[node * 6 + 3]) < 1.0e-9 &&
                         fabs(nodal_strain[node * 6 + 4]) < 1.0e-9 &&
                         fabs(nodal_strain[node * 6 + 5]) < 1.0e-9,
                     "CAX8R 四点外推其余应变分量应为零");
        }
        free(cache.local_stiffness);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试十二种二维完全积分实体在 *STEP,NLGEOM 下的 Neo-Hooke 超弹性正例
 * 和小应变极限：每种单元分别运行超弹性小载荷与等效线弹性静力，比较位移
 * 和反力，检查平面应力单元 σzz 近似为零。
 */
static void test_2d_hyperelastic_element_types(void)
{
    static const char *const names[12] = {
        "CPE3", "CPE4", "CPE6", "CPE8",
        "CPS3", "CPS4", "CPS6", "CPS8",
        "CAX3", "CAX4", "CAX6", "CAX8"
    };
    const char *hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    const double young = 295.08196721311475;
    const double poisson = 0.47540983606557374;
    char linear_material[256];
    char section_text[256];
    char load_text[256];
    char hyper_input[8192];
    char linear_input[8192];
    char name[128];
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    int type_index;
    int status;

    snprintf(linear_material, sizeof(linear_material),
             "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young, poisson);
    for (type_index = 0; type_index < 12; ++type_index) {
        CcxModel hyper_model;
        CcxAnalysisSpec hyper_spec;
        CcxStaticResult hyper_result;
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxError error;
        const char *mesh;
        const char *section;
        const char *boundary;
        const char *load;
        size_t dof_count;
        size_t stress_count;
        double scale;
        double difference;
        size_t i;

        if (type_index < 4) {
            mesh = nl_2d_meshes[type_index];
            section = nl_2d_sections[type_index];
            boundary = nl_2d_boundaries[type_index];
            load = nl_2d_loads[type_index];
        } else if (type_index < 8) {
            int index = type_index - 4;

            mesh = nl_2d_cps_meshes[index];
            section = nl_2d_sections[index];
            boundary = nl_2d_boundaries[index];
            load = nl_2d_loads[index];
        } else {
            int index = type_index - 4;

            mesh = nl_2d_meshes[index];
            section = nl_2d_sections[index];
            boundary = nl_2d_boundaries[index];
            load = nl_2d_loads[index];
        }
        snprintf(load_text, sizeof(load_text), "*CLOAD\n%s", load);
        snprintf(section_text, sizeof(section_text),
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s", section);
        NL_REQUIRE(build_2d_nl_case_text(
                       hyper_input, sizeof(hyper_input), mesh, NULL, NULL,
                       hyper_material, section_text, boundary, "", ",NLGEOM",
                       "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维超弹性单元输入失败");
        snprintf(name, sizeof(name), "nl_2d_hyper_type_%s.inp",
                 names[type_index]);
        status = run_nl_case(name, hyper_input, &hyper_model, &hyper_spec,
                             &hyper_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(build_2d_nl_case_text(
                       linear_input, sizeof(linear_input), mesh, NULL, NULL,
                       linear_material, section_text, boundary, "", "",
                       "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维等效线弹性单元输入失败");
        snprintf(name, sizeof(name), "nl_2d_hyper_type_%s_linear.inp",
                 names[type_index]);
        status = run_nl_case(name, linear_input, &linear_model, &linear_spec,
                             &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(hyper_result.is_nonlinear == 1 &&
                     linear_result.is_nonlinear == 0,
                 "二维超弹性单元应走非线性静力路径");
        dof_count = (size_t)hyper_model.node_count * 3;
        stress_count =
            (size_t)hyper_result.element_ip_offset[hyper_model.element_count] *
            6;
        scale = array_max_abs_value(linear_result.displacements, dof_count);
        NL_CHECK(scale > 0.0, "二维超弹性小载荷应产生非零位移");
        difference = array_max_abs_difference(
            linear_result.displacements, hyper_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * fmax(scale, 1.0e-12) + 1.0e-12,
                 "二维超弹性小载荷位移应与等效线弹性一致");
        scale = array_max_abs_value(linear_result.reactions, dof_count);
        difference = array_max_abs_difference(
            linear_result.reactions, hyper_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * fmax(scale, 1.0e-12) + 1.0e-12,
                 "二维超弹性小载荷反力应与等效线弹性一致");
        scale = array_max_abs_value(hyper_result.element_stress,
                                    stress_count);
        NL_CHECK(scale > 0.0 && isfinite(scale),
                 "二维超弹性积分点应力应为有限非零值");
        if (type_index >= 4 && type_index < 8) {
            double max_zz = 0.0;

            for (i = 0; i < stress_count / 6; ++i) {
                max_zz = fmax(max_zz,
                              fabs(hyper_result.element_stress[i * 6 + 2]));
            }
            NL_CHECK(max_zz <= 1.0e-6 * fmax(1.0, scale),
                     "平面应力超弹性积分点 σzz 应近似为零");
        }
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&hyper_result);
        ccx_analysis_spec_free(&hyper_spec);
        ccx_model_free(&hyper_model);
    }
}

/*
 * 测试全部现有可压缩超弹性模型及 N 取值在 CPE4、CPS4、CAX4 上的小应变
 * 极限：由单位变形处切线提取等效 E、nu，再运行相同网格和载荷的线弹性
 * 对照，比较位移和反力；同时检查平面应力 σzz 近似为零。
 */
static void test_2d_hyperelastic_models(void)
{
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    char hyper_material[512];
    char linear_material[256];
    char section_text[256];
    char load_text[256];
    char hyper_input[8192];
    char linear_input[8192];
    char name[128];
    size_t material_index;
    int model_type;
    int status;

    for (material_index = 0;
         material_index <
         sizeof(nl_hyperelastic_material_texts) /
             sizeof(nl_hyperelastic_material_texts[0]);
         ++material_index) {
        for (model_type = 0; model_type < 3; ++model_type) {
            CcxModel hyper_model;
            CcxAnalysisSpec hyper_spec;
            CcxStaticResult hyper_result;
            CcxModel linear_model;
            CcxAnalysisSpec linear_spec;
            CcxStaticResult linear_result;
            CcxError error;
            const char *mesh;
            const char *section;
            const char *boundary;
            const char *load;
            double young = 0.0;
            double poisson = 0.0;
            size_t dof_count;
            size_t stress_count;
            double scale;
            double difference;
            size_t i;

            if (model_type == 0) {
                mesh = nl_2d_meshes[1];
                section = "1.\n";
                boundary = nl_2d_boundaries[1];
                load = nl_2d_loads[1];
            } else if (model_type == 1) {
                mesh = nl_2d_cps_meshes[1];
                section = "1.\n";
                boundary = nl_2d_boundaries[1];
                load = nl_2d_loads[1];
            } else {
                mesh = nl_2d_meshes[5];
                section = "";
                boundary = nl_2d_boundaries[5];
                load = nl_2d_loads[5];
            }
            snprintf(hyper_material, sizeof(hyper_material),
                     "*MATERIAL,NAME=M\n%s",
                     nl_hyperelastic_material_texts[material_index]);
            snprintf(section_text, sizeof(section_text),
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s", section);
            snprintf(load_text, sizeof(load_text), "*CLOAD\n%s", load);
            NL_REQUIRE(build_2d_nl_case_text(
                           hyper_input, sizeof(hyper_input), mesh, NULL,
                           NULL, hyper_material, section_text, boundary, "",
                           ",NLGEOM", "*STATIC\n1.,1.\n", "", load_text,
                           print_text),
                       "构造多模型二维超弹性输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_hyper_model%zu_type%d.inp", material_index,
                     model_type);
            status = run_nl_case(name, hyper_input, &hyper_model,
                                 &hyper_spec, &hyper_result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            status = nl_test_hyperelastic_moduli(
                &hyper_model.materials[0], &young, &poisson, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            snprintf(linear_material, sizeof(linear_material),
                     "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                     poisson);
            NL_REQUIRE(build_2d_nl_case_text(
                           linear_input, sizeof(linear_input), mesh, NULL,
                           NULL, linear_material, section_text, boundary,
                           "", "",
                           "*STATIC\n1.,1.\n", "", load_text, print_text),
                       "构造多模型等效线弹性输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_hyper_model%zu_type%d_linear.inp",
                     material_index, model_type);
            status = run_nl_case(name, linear_input, &linear_model,
                                 &linear_spec, &linear_result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(hyper_result.is_nonlinear == 1 &&
                         linear_result.is_nonlinear == 0,
                     "多模型二维超弹性应走非线性静力路径");
            dof_count = (size_t)hyper_model.node_count * 3;
            stress_count =
                (size_t)hyper_result
                    .element_ip_offset[hyper_model.element_count] *
                6;
            scale = array_max_abs_value(linear_result.displacements,
                                        dof_count);
            NL_CHECK(scale > 0.0,
                     "多模型二维超弹性小载荷应产生非零位移");
            difference = array_max_abs_difference(
                linear_result.displacements, hyper_result.displacements,
                dof_count);
            NL_CHECK(difference <= 2.0e-3 * fmax(scale, 1.0e-12) +
                                       1.0e-12,
                     "多模型二维超弹性小载荷位移应与等效线弹性一致");
            scale = array_max_abs_value(linear_result.reactions, dof_count);
            difference = array_max_abs_difference(
                linear_result.reactions, hyper_result.reactions, dof_count);
            NL_CHECK(difference <= 2.0e-3 * fmax(scale, 1.0e-12) +
                                       1.0e-12,
                     "多模型二维超弹性小载荷反力应与等效线弹性一致");
            scale = array_max_abs_value(hyper_result.element_stress,
                                        stress_count);
            NL_CHECK(scale > 0.0 && isfinite(scale),
                     "多模型二维超弹性应力应为有限非零值");
            if (model_type == 1) {
                double max_zz = 0.0;

                for (i = 0; i < stress_count / 6; ++i) {
                    max_zz = fmax(
                        max_zz,
                        fabs(hyper_result.element_stress[i * 6 + 2]));
                }
                NL_CHECK(max_zz <= 1.0e-6 * fmax(1.0, scale),
                         "多模型平面应力超弹性 σzz 应近似为零");
            }
            ccx_static_result_free(&linear_result);
            ccx_analysis_spec_free(&linear_spec);
            ccx_model_free(&linear_model);
            ccx_static_result_free(&hyper_result);
            ccx_analysis_spec_free(&hyper_spec);
            ccx_model_free(&hyper_model);
        }
    }
}

/*
 * 测试 CPE4 平面应变超弹性单元与同构 C3D8 三维单元在相同均质变形下
 *的一致性和能量共轭：比较积分点 Green-Lagrange 应变/Cauchy 应力、平面内
 * 节点力、切线子块和 f·u 与参考材料应力虚功。覆盖全部现有超弹性模型。
 */
static void test_2d_hyperelastic_3d_consistency(void)
{
    static const char *const cube_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E\n1,1,2,3,4,5,6,7,8\n";
    const double f11 = 1.12;
    const double f12 = 0.08;
    const double f21 = -0.03;
    const double f22 = 1.06;
    size_t material_index;

    for (material_index = 0;
         material_index <
         sizeof(nl_hyperelastic_material_texts) /
             sizeof(nl_hyperelastic_material_texts[0]);
         ++material_index) {
        CcxModel model2;
        CcxAnalysisSpec spec2;
        CcxNlElementCache cache2;
        CcxModel model3;
        CcxAnalysisSpec spec3;
        CcxNlElementCache cache3;
        CcxError error;
        CcxSolidPointResult points2[27];
        CcxSolidPointResult points3[27];
        double u2[CCX_MAX_ELEMENT_DOFS];
        double u3[CCX_MAX_ELEMENT_DOFS];
        double f2[CCX_MAX_ELEMENT_DOFS];
        double f3[CCX_MAX_ELEMENT_DOFS];
        double k2[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double k3[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double deformation[3][3];
        double reference_stress[6];
        double reference_tangent[36];
        double h[3][3];
        double dc[3][3];
        double de[6];
        double f_dot_u = 0.0;
        double energy_derivative = 0.0;
        double scale;
        double max_difference;
        int point_count2 = 0;
        int point_count3 = 0;
        int node;
        int i;
        int j;
        int k;
        int status;

        status = nl_test_parse_hyper_element(
            "nl_2d_hyper_3d2.inp", nl_2d_meshes[1], "1.\n",
            nl_hyperelastic_material_texts[material_index], &model2, &spec2,
            &cache2, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(cache2.solid.dimension == 2 &&
                       cache2.node_count == 4,
                   "二维超弹性对照单元缓存无效");
        status = nl_test_parse_hyper_element(
            "nl_2d_hyper_3d3.inp", cube_mesh, "",
            nl_hyperelastic_material_texts[material_index], &model3, &spec3,
            &cache3, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(cache3.solid.dimension == 3 &&
                       cache3.node_count == 8,
                   "三维超弹性对照单元缓存无效");
        memset(u2, 0, sizeof(u2));
        memset(u3, 0, sizeof(u3));
        for (node = 0; node < 4; ++node) {
            double x = cache2.reference_coordinates[node][0];
            double y = cache2.reference_coordinates[node][1];
            double ux = (f11 - 1.0) * x + f12 * y;
            double uy = f21 * x + (f22 - 1.0) * y;

            u2[node * 2] = ux;
            u2[node * 2 + 1] = uy;
            u3[node * 3] = ux;
            u3[node * 3 + 1] = uy;
            u3[(node + 4) * 3] = ux;
            u3[(node + 4) * 3 + 1] = uy;
        }
        status = nl_solid_internal(&cache2, u2, f2, k2, points2,
                                   &point_count2, NULL, NULL, NULL, NULL,
                                   0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        status = nl_solid_internal(&cache3, u3, f3, k3, points3,
                                   &point_count3, NULL, NULL, NULL, NULL,
                                   0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(point_count2 == 4 && point_count3 == 8,
                 "CPE4 与 C3D8 积分点数量应符合积分规则");
        max_difference = 0.0;
        scale = 1.0;
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(points2[0].strain[i]));
            scale = fmax(scale, fabs(points2[0].stress[i]));
        }
        for (i = 0; i < point_count2; ++i) {
            for (j = 0; j < 6; ++j) {
                max_difference = fmax(
                    max_difference,
                    fabs(points2[i].strain[j] - points2[0].strain[j]));
                max_difference = fmax(
                    max_difference,
                    fabs(points2[i].stress[j] - points2[0].stress[j]));
            }
        }
        for (i = 0; i < point_count3; ++i) {
            for (j = 0; j < 6; ++j) {
                max_difference = fmax(
                    max_difference,
                    fabs(points3[i].strain[j] - points2[0].strain[j]));
                max_difference = fmax(
                    max_difference,
                    fabs(points3[i].stress[j] - points2[0].stress[j]));
            }
        }
        NL_CHECK(max_difference <= 1.0e-8 * scale,
                 "二维与三维同构变形的应变和 Cauchy 应力应一致");
        max_difference = 0.0;
        scale = 0.0;
        for (node = 0; node < 4; ++node) {
            for (i = 0; i < 2; ++i) {
                double combined = f3[node * 3 + i] +
                                  f3[(node + 4) * 3 + i];

                scale = fmax(scale, fabs(f2[node * 2 + i]));
                max_difference = fmax(
                    max_difference,
                    fabs(combined - f2[node * 2 + i]));
            }
        }
        NL_CHECK(max_difference <= 1.0e-7 * fmax(1.0, scale),
                 "二维平面应变节点力应与三维同构路径叠加结果一致");
        max_difference = 0.0;
        scale = 0.0;
        for (i = 0; i < 8; ++i) {
            int node_i = i / 2;
            int direction_i = i % 2;
            int dof_i0 = node_i * 3 + direction_i;
            int dof_i1 = (node_i + 4) * 3 + direction_i;

            for (j = 0; j < 8; ++j) {
                int node_j = j / 2;
                int direction_j = j % 2;
                int dof_j0 = node_j * 3 + direction_j;
                int dof_j1 = (node_j + 4) * 3 + direction_j;
                double candidate =
                    k3[(size_t)dof_i0 * 24 + (size_t)dof_j0] +
                    k3[(size_t)dof_i0 * 24 + (size_t)dof_j1] +
                    k3[(size_t)dof_i1 * 24 + (size_t)dof_j0] +
                    k3[(size_t)dof_i1 * 24 + (size_t)dof_j1];

                scale = fmax(scale,
                             fabs(k2[(size_t)i * 8 + (size_t)j]));
                max_difference = fmax(
                    max_difference,
                    fabs(candidate -
                         k2[(size_t)i * 8 + (size_t)j]));
            }
        }
        NL_CHECK(max_difference <= 1.0e-7 * fmax(1.0, scale),
                 "二维平面应变切线应与三维同构路径子块一致");
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                deformation[i][j] = (i == j) ? 1.0 : 0.0;
            }
        }
        deformation[0][0] = f11;
        deformation[0][1] = f12;
        deformation[1][0] = f21;
        deformation[1][1] = f22;
        status = ccx_neo_hooke_stress_tangent(cache2.material, deformation,
                                              reference_stress,
                                              reference_tangent, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                h[i][j] = deformation[i][j] - ((i == j) ? 1.0 : 0.0);
            }
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                dc[i][j] = 0.0;
                for (k = 0; k < 3; ++k) {
                    dc[i][j] += h[k][i] * deformation[k][j] +
                                deformation[k][i] * h[k][j];
                }
            }
        }
        de[0] = 0.5 * dc[0][0];
        de[1] = 0.5 * dc[1][1];
        de[2] = 0.5 * dc[2][2];
        de[3] = dc[0][1];
        de[4] = dc[0][2];
        de[5] = dc[1][2];
        for (i = 0; i < 8; ++i) {
            f_dot_u += f2[i] * u2[i];
        }
        for (i = 0; i < 6; ++i) {
            energy_derivative += reference_stress[i] * de[i];
        }
        NL_CHECK(fabs(f_dot_u - energy_derivative) <=
                     1.0e-7 * fmax(1.0, fabs(energy_derivative)),
                 "二维超弹性内力虚功 f·u 应等于材料应力能量导数");
        free(cache2.local_stiffness);
        free(cache3.local_stiffness);
        ccx_analysis_spec_free(&spec2);
        ccx_model_free(&model2);
        ccx_analysis_spec_free(&spec3);
        ccx_model_free(&model3);
    }
}

/*
 * 测试平面应变 CPE4 块体 Neo-Hooke 超弹性大变形解析解：双轴规定位移、
 * 单轴横向自由伸缩和简单剪切三种工况，检查 Green-Lagrange 应变、
 * Cauchy 应力、反力虚功和自由方程残差；横向伸长由测试内独立解析公式求得。
 */
static void test_2d_hyperelastic_plane_strain_analytical(void)
{
    const double c10 = 50.0;
    const double d1 = 0.001;
    char input[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    double scale;
    double lambda_x;
    double lambda_y;
    double lateral;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    int status;
    int i;

    lambda_x = 1.075;
    lambda_y = 0.95;
    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_plane_biaxial.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lambda_x;
    deformation[1][1] = lambda_y;
    deformation[2][2] = 1.0;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lambda_x * lambda_x - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[1] -
                      0.5 * (lambda_y * lambda_y - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-9 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "平面应变超弹性双轴 Green-Lagrange 应变应与解析解一致");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "平面应变超弹性双轴 Cauchy 应力应与解析解一致");
    }
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lambda_x * second_piola[0] * 2.0;
    NL_CHECK(fabs(sum_right - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变超弹性双轴右边界反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变超弹性双轴左右边界反力应平衡");
    expected = lambda_y * second_piola[1] * 2.0;
    NL_CHECK(fabs(sum_top - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变超弹性双轴顶边反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应变超弹性双轴自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    lambda_y = 1.1;
    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,0.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_plane_uniaxial.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    lateral = nl_test_neohooke_lateral_stretch(c10, d1, lambda_y, 1);
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lateral;
    deformation[1][1] = lambda_y;
    deformation[2][2] = 1.0;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (lateral - 1.0) * 2.0) < 1.0e-9,
             "平面应变超弹性单轴横向自由伸缩位移应与解析横向伸长一致");
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lateral * lateral - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12,
             "平面应变超弹性单轴 Green-Lagrange 应变应与解析解一致");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "平面应变超弹性单轴 Cauchy 应力应与解析解一致");
    }
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-7,
             "平面应变超弹性单轴自由侧边 x 反力应为零");
    expected = lambda_y * second_piola[1] * 2.0;
    NL_CHECK(fabs(sum_top - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变超弹性单轴顶边反力应与解析解一致");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应变超弹性单轴自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        char shear_input[16384];
        size_t used = 0;
        const double gamma = 0.2;
        int node;
        int i;
        int j;

        append_format(shear_input, sizeof(shear_input), &used, "%s",
                      nl_2d_block_mesh_text);
        append_format(shear_input, sizeof(shear_input), &used,
                      "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                      "50.,0.001\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                      "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                      "*BOUNDARY\n");
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double ux = gamma * (double)j;

                node = j * 3 + i + 1;
                if (node == 5) {
                    continue;
                }
                append_format(shear_input, sizeof(shear_input), &used,
                              "%d,1,1,%.12f\n%d,2,2,0.\n", node, ux, node);
            }
        }
        append_format(shear_input, sizeof(shear_input), &used,
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n");
        status = run_nl_case("nl_2d_hyper_plane_shear.inp", shear_input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memset(deformation, 0, sizeof(deformation));
        deformation[0][0] = 1.0;
        deformation[0][1] = gamma;
        deformation[1][1] = 1.0;
        deformation[2][2] = 1.0;
        nl_test_neohooke_reference(c10, d1,
                                   (const double (*)[3])deformation,
                                   second_piola, cauchy);
        NL_CHECK(fabs(result.element_strain[0]) < 1.0e-10 &&
                     fabs(result.element_strain[1] -
                          0.5 * gamma * gamma) < 1.0e-10 &&
                     fabs(result.element_strain[2]) < 1.0e-12 &&
                     fabs(result.element_strain[3] - gamma) < 1.0e-10 &&
                     fabs(result.element_strain[4]) < 1.0e-12 &&
                     fabs(result.element_strain[5]) < 1.0e-12,
                 "平面应变超弹性简单剪切 Green-Lagrange 应变应与解析解一致");
        scale = 1.0;
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(cauchy[i]));
        }
        for (i = 0; i < 6; ++i) {
            NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                         1.0e-7 * scale,
                     "平面应变超弹性简单剪切 Cauchy 应力应与解析解一致");
        }
        NL_CHECK(result.max_free_residual < 1.0e-8,
                 "平面应变超弹性简单剪切残差应收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试平面应力 CPS4 块体 Neo-Hooke 超弹性单轴有限变形：对多个轴向伸长
 * 求解满足 Szz=0 的厚度伸长，检查 λz、Ezz、厚度收缩、Cauchy 应力
 * σzz=0、侧向自由位移和反力平衡；参考解由测试内独立解析公式二分求得。
 */
static void test_2d_hyperelastic_plane_stress_analytical(void)
{
    static const double stretches[3] = {0.9, 1.1, 1.3};
    const double c10 = 50.0;
    const double d1 = 0.001;
    char input[8192];
    char name[128];
    const int right_nodes[3] = {3, 6, 9};
    const int top_nodes[3] = {7, 8, 9};
    int level;

    for (level = 0; level < 3; ++level) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        double lambda_y = stretches[level];
        double lateral;
        double deformation[3][3];
        double second_piola[6];
        double cauchy[6];
        double sum_right;
        double sum_top;
        double expected;
        double scale;
        int i;
        int status;

        snprintf(input, sizeof(input),
                 "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                 "50.,0.001\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                 "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
                 "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                 "*BOUNDARY\nTOP,2,2,%.17g\n"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_cps_block_mesh_text, (lambda_y - 1.0) * 2.0);
        snprintf(name, sizeof(name),
                 "nl_2d_hyper_plane_stress_%d.inp", level);
        status = run_nl_case(name, input, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        lateral = nl_test_neohooke_lateral_stretch(c10, d1, lambda_y, 0);
        memset(deformation, 0, sizeof(deformation));
        deformation[0][0] = lateral;
        deformation[1][1] = lambda_y;
        deformation[2][2] = lateral;
        nl_test_neohooke_reference(c10, d1,
                                   (const double (*)[3])deformation,
                                   second_piola, cauchy);
        NL_CHECK(fabs(result.element_strain[0] -
                      0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                     fabs(result.element_strain[1] -
                          0.5 * (lambda_y * lambda_y - 1.0)) < 1.0e-8 &&
                     fabs(result.element_strain[2] -
                          0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                     fabs(result.element_strain[3]) < 1.0e-9,
                 "平面应力超弹性单轴 Green-Lagrange 应变应含 Szz=0 确定的 Ezz");
        scale = 1.0;
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(cauchy[i]));
        }
        for (i = 0; i < 6; ++i) {
            NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                         1.0e-6 * scale,
                     "平面应力超弹性 Cauchy 应力应与解析解一致");
        }
        NL_CHECK(fabs(result.element_stress[2]) <= 1.0e-6 * scale,
                 "平面应力超弹性 Cauchy σzz 应约为零");
        NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                      (lateral - 1.0) * 2.0) < 1.0e-8,
                 "平面应力超弹性单轴横向厚度收缩位移应与解析 λz 一致");
        NL_CHECK(fabs(1.0 + 2.0 * result.element_strain[2] -
                      lateral * lateral) < 1.0e-9 &&
                     lateral > 0.0,
                 "平面应力超弹性厚度伸长应满足 λz=sqrt(1+2*Ezz)");
        sum_right = 0.0;
        sum_top = 0.0;
        for (i = 0; i < 3; ++i) {
            sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
            sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
        }
        NL_CHECK(fabs(sum_right) < 1.0e-7,
                 "平面应力超弹性单轴侧边自由反力应为零");
        expected = lambda_y * second_piola[1] * 2.0;
        NL_CHECK(fabs(sum_top - expected) <
                     1.0e-7 * fmax(1.0, fabs(expected)),
                 "平面应力超弹性单轴顶边反力应与解析解一致");
        NL_CHECK(result.max_free_residual < 1.0e-8,
                 "平面应力超弹性单轴自由方程残差应收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试轴对称 CAX4 均质大变形 Neo-Hooke 超弹性解析解：u_r=a*r、u_z=b*z
 * 对应 F=diag(λr,λ轴向,λθ=λr)，检查 Green-Lagrange 应变、Cauchy 应力
 * （含环向分量）和径向/轴向反力虚功恒等式，参考应力由独立解析公式计算。
 */
static void test_2d_hyperelastic_axisymmetric_analytical(void)
{
    static const char *const homogeneous_input =
        "*NODE,NSET=NALL\n"
        "1,1,0\n2,1.5,0\n3,2,0\n"
        "4,1,0.5\n5,1.5,0.5\n6,2,0.5\n"
        "7,1,1\n8,1.5,1\n9,2,1\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n"
        "1,1,1,0.1\n2,1,1,0.15\n3,1,1,0.2\n4,1,1,0.1\n"
        "6,1,1,0.2\n7,1,1,0.1\n8,1,1,0.15\n9,1,1,0.2\n"
        "1,2,2,0.\n2,2,2,0.\n3,2,2,0.\n4,2,2,0.025\n"
        "6,2,2,0.025\n7,2,2,0.05\n8,2,2,0.05\n9,2,2,0.05\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    const double pi = 3.14159265358979323846;
    const double c10 = 50.0;
    const double d1 = 0.001;
    const double lambda_r = 1.1;
    const double lambda_axial = 1.05;
    const double volume0 = 3.0 * pi;
    const double node_radius[9] = {1.0, 1.5, 2.0, 1.0, 1.5, 2.0,
                                   1.0, 1.5, 2.0};
    const double node_z[9] = {0.0, 0.0, 0.0, 0.5, 0.5, 0.5,
                              1.0, 1.0, 1.0};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    double radial_sum = 0.0;
    double axial_sum = 0.0;
    double expected_radial;
    double expected_axial;
    double scale;
    int status;
    int i;

    status = run_nl_case("nl_2d_hyper_axisym_homogeneous.inp",
                         homogeneous_input, &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lambda_r;
    deformation[1][1] = lambda_axial;
    deformation[2][2] = lambda_r;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lambda_r * lambda_r - 1.0)) < 1.0e-10 &&
                 fabs(result.element_strain[1] -
                      0.5 * (lambda_axial * lambda_axial - 1.0)) <
                     1.0e-10 &&
                 fabs(result.element_strain[2] -
                      0.5 * (lambda_r * lambda_r - 1.0)) < 1.0e-10 &&
                 fabs(result.element_strain[3]) < 1.0e-10 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "轴对称超弹性均匀变形应变应含径向、轴向和环向分量");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "轴对称超弹性 Cauchy 应力应与解析解一致");
    }
    for (i = 0; i < 9; ++i) {
        radial_sum += result.reactions[i * 3 + 0] * node_radius[i];
        axial_sum += result.reactions[i * 3 + 1] * node_z[i];
    }
    expected_radial =
        lambda_r * (second_piola[0] + second_piola[2]) * volume0;
    NL_CHECK(fabs(radial_sum - expected_radial) <
                 1.0e-7 * fmax(1.0, fabs(expected_radial)),
             "轴对称超弹性径向反力应满足 ΣR_r*r=λr(Srr+Sθθ)V0 虚功恒等式");
    expected_axial = lambda_axial * second_piola[1] * volume0;
    NL_CHECK(fabs(axial_sum - expected_axial) <
                 1.0e-7 * fmax(1.0, fabs(expected_axial)),
             "轴对称超弹性轴向反力应满足 ΣR_z*z=λz*Szz*V0 虚功恒等式");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "轴对称超弹性均匀大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应变 CPE4 与平面应力 CPS4 块体在 Neo-Hooke 超弹性下的有限刚体
 * 转动客观性：绕原点转动 0.5 弧度并约束除中心节点外的全部节点，检查位移
 * 等于 (R-I)X、Green-Lagrange 应变、Cauchy 应力和反力均为零。
 */
static void test_2d_hyperelastic_objectivity(void)
{
    const double angle = 0.5;
    const double cosine = cos(angle);
    const double sine = sin(angle);
    const char *meshes[2] = {
        nl_2d_block_mesh_text, nl_2d_cps_block_mesh_text
    };
    const char *names[2] = {"CPE4", "CPS4"};
    char text[16384];
    char name[128];
    int mesh_index;

    for (mesh_index = 0; mesh_index < 2; ++mesh_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        size_t used = 0;
        double max_displacement_error = 0.0;
        int node;
        int i;
        int j;
        int status;

        append_format(text, sizeof(text), &used, "%s", meshes[mesh_index]);
        append_format(text, sizeof(text), &used,
                      "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                      "50.,0.001\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                      "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                      "*BOUNDARY\n");
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double node_x = (double)i;
                double node_y = (double)j;
                double ux =
                    (cosine - 1.0) * node_x - sine * node_y;
                double uy =
                    sine * node_x + (cosine - 1.0) * node_y;

                node = j * 3 + i + 1;
                if (node == 5) {
                    continue;
                }
                append_format(text, sizeof(text), &used,
                              "%d,1,1,%.12f\n%d,2,2,%.12f\n", node, ux,
                              node, uy);
            }
        }
        append_format(text, sizeof(text), &used,
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n");
        snprintf(name, sizeof(name), "nl_2d_hyper_rotation_%s.inp",
                 names[mesh_index]);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double node_x = (double)i;
                double node_y = (double)j;
                double expected_x =
                    (cosine - 1.0) * node_x - sine * node_y;
                double expected_y =
                    sine * node_x + (cosine - 1.0) * node_y;
                double error_x;
                double error_y;

                node = j * 3 + i + 1;
                error_x = fabs(result.displacements[(node - 1) * 3 + 0] -
                               expected_x);
                error_y = fabs(result.displacements[(node - 1) * 3 + 1] -
                               expected_y);
                max_displacement_error =
                    fmax(max_displacement_error, fmax(error_x, error_y));
            }
        }
        NL_CHECK(max_displacement_error < 1.0e-10,
                 "超弹性有限刚体转动下节点位移应等于 (R-I)X");
        NL_CHECK(array_max_abs_value(
                     result.element_strain,
                     6 * result.element_ip_offset[model.element_count]) <
                     1.0e-10,
                 "超弹性有限刚体转动下 Green-Lagrange 应变应为零");
        NL_CHECK(array_max_abs_value(
                     result.element_stress,
                     6 * result.element_ip_offset[model.element_count]) <
                     1.0e-6 &&
                     array_max_abs_value(
                         result.reactions, (size_t)model.node_count * 3) <
                         1.0e-6,
                 "超弹性有限刚体转动下应力和反力应为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查二维超弹性单元在均质变形下的切线对称性、中心差分一致性、能量共轭。
 * name：测试输入文件名；mesh、section：单单元网格和截面厚度行；
 * hyper_text：超弹性材料文本；plane_stress：是否平面应力单元；
 * axisymmetric：是否轴对称单元；volume：参考构型体积（含厚度或 2*pi*r）；
 * deformation：预期 3x3 变形梯度（平面应力时厚度分量由积分点 Ezz 反算）。
 * 无返回值；检查结果直接累计到测试计数。
 */
static void check_2d_hyperelastic_tangent_energy(
    const char *name, const char *mesh, const char *section,
    const char *hyper_text, int plane_stress, int axisymmetric,
    double volume, const double deformation[3][3])
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxNlElementCache cache;
    CcxError error;
    CcxSolidPointResult points[27];
    double u_local[CCX_MAX_ELEMENT_DOFS];
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double k_local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double f_plus[CCX_MAX_ELEMENT_DOFS];
    double f_minus[CCX_MAX_ELEMENT_DOFS];
    double perturbed[CCX_MAX_ELEMENT_DOFS];
    double f_used[3][3];
    double f_copy[3][3];
    double h[3][3];
    double dc[3][3];
    double de[6];
    double reference_stress[6];
    double reference_tangent[36];
    double f_dot_u = 0.0;
    double energy_derivative = 0.0;
    double max_stiffness = 0.0;
    double max_difference;
    double step = 1.0e-7;
    int point_count = 0;
    int dof_count;
    int node;
    int i;
    int j;
    int k;
    int status;

    status = nl_test_parse_hyper_element(name, mesh, section, hyper_text,
                                         &model, &spec, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    dof_count = cache.local_dof_count;
    NL_REQUIRE(dof_count <= CCX_MAX_ELEMENT_DOFS,
               "二维超弹性单元自由度数超限");
    memset(u_local, 0, sizeof(u_local));
    for (node = 0; node < cache.node_count; ++node) {
        double x = cache.reference_coordinates[node][0];
        double y = cache.reference_coordinates[node][1];

        if (axisymmetric) {
            u_local[node * 2] = (deformation[0][0] - 1.0) * x;
            u_local[node * 2 + 1] = (deformation[1][1] - 1.0) * y;
        } else {
            u_local[node * 2] = (deformation[0][0] - 1.0) * x +
                                deformation[0][1] * y;
            u_local[node * 2 + 1] = deformation[1][0] * x +
                                    (deformation[1][1] - 1.0) * y;
        }
    }
    status = nl_solid_internal(&cache, u_local, f_local, k_local, points,
                               &point_count, NULL, NULL, NULL, NULL, 0.0,
                               0.0, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            max_stiffness =
                fmax(max_stiffness,
                     fabs(k_local[(size_t)i * (size_t)dof_count +
                                  (size_t)j]));
        }
    }
    NL_CHECK(max_stiffness > 0.0, "二维超弹性切线刚度应为非零");
    for (i = 0; i < dof_count; ++i) {
        for (j = i + 1; j < dof_count; ++j) {
            NL_CHECK(
                fabs(k_local[(size_t)i * (size_t)dof_count + (size_t)j] -
                     k_local[(size_t)j * (size_t)dof_count + (size_t)i]) <=
                    1.0e-8 * fmax(1.0, max_stiffness),
                "二维超弹性切线刚度应保持对称");
        }
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] += step;
        status = nl_solid_internal(&cache, perturbed, f_plus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = nl_solid_internal(&cache, perturbed, f_minus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double derivative =
                (f_plus[i] - f_minus[i]) / (2.0 * step);
            NL_CHECK(
                fabs(derivative -
                     k_local[(size_t)i * (size_t)dof_count + (size_t)j]) <=
                    1.0e-3 * fmax(1.0, max_stiffness),
                "二维超弹性切线应与内力中心差分一致");
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            f_used[i][j] = deformation[i][j];
        }
    }
    if (plane_stress) {
        double factor = 1.0 + 2.0 * points[0].strain[2];

        NL_REQUIRE(factor > 0.0 && isfinite(factor),
                   "平面应力超弹性积分点 Ezz 应给出正厚度伸长");
        f_used[2][2] = sqrt(factor);
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            f_copy[i][j] = f_used[i][j];
        }
    }
    status = ccx_neo_hooke_stress_tangent(cache.material, f_copy,
                                          reference_stress,
                                          reference_tangent, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            h[i][j] = f_used[i][j] - ((i == j) ? 1.0 : 0.0);
        }
    }
    if (!axisymmetric) {
        h[2][2] = 0.0;
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            dc[i][j] = 0.0;
            for (k = 0; k < 3; ++k) {
                dc[i][j] += h[k][i] * f_used[k][j] +
                            f_used[k][i] * h[k][j];
            }
        }
    }
    de[0] = 0.5 * dc[0][0];
    de[1] = 0.5 * dc[1][1];
    de[2] = 0.5 * dc[2][2];
    de[3] = dc[0][1];
    de[4] = dc[0][2];
    de[5] = dc[1][2];
    for (i = 0; i < dof_count; ++i) {
        f_dot_u += f_local[i] * u_local[i];
    }
    for (i = 0; i < 6; ++i) {
        energy_derivative += reference_stress[i] * de[i];
    }
    energy_derivative *= volume;
    max_difference = fabs(f_dot_u - energy_derivative);
    NL_CHECK(max_difference <=
                 1.0e-6 * fmax(1.0, fabs(energy_derivative)),
             "二维超弹性内力虚功 f·u 应等于参考材料应力虚功");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维超弹性切线对称、中心差分一致和能量共轭：平面应变 CPE4、
 * 平面应力 CPS4 和轴对称 CAX4 均取均质有限变形，分别覆盖 Neo-Hooke
 * 及 Ogden N=3 材料。
 */
static void test_2d_hyperelastic_tangent_energy(void)
{
    const double plane_deformation[3][3] = {
        {1.12, 0.06, 0.0}, {-0.02, 0.97, 0.0}, {0.0, 0.0, 1.0}
    };
    const double axisym_deformation[3][3] = {
        {1.1, 0.0, 0.0}, {0.0, 1.05, 0.0}, {0.0, 0.0, 1.1}
    };
    const double pi = 3.14159265358979323846;
    const char *neo = nl_hyperelastic_material_texts[0];
    const char *ogden3 = nl_hyperelastic_material_texts[6];

    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_cpe4.inp", nl_2d_meshes[1], "1.\n", neo, 0, 0,
        1.0, plane_deformation);
    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_cps4.inp", nl_2d_cps_meshes[1], "1.\n", neo, 1,
        0, 1.0, plane_deformation);
    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_cax4.inp", nl_2d_meshes[5], "", neo, 0, 1,
        3.0 * pi, axisym_deformation);
    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_ogden_cpe4.inp", nl_2d_meshes[1], "1.\n", ogden3,
        0, 0, 1.0, plane_deformation);
    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_ogden_cps4.inp", nl_2d_cps_meshes[1], "1.\n",
        ogden3, 1, 0, 1.0, plane_deformation);
}

/*
 * 测试十二种二维完全积分实体在 Neo-Hooke 超弹性下的大变形规定位移：
 * 在各自自由自由度边界上增加一个非零指定位移，检查计算收敛、位移达到
 * 规定值、积分点 Green-Lagrange 应变/Cauchy 应力有限非零、平面应力
 * σzz≈0 和反力非零。
 */
static void test_2d_hyperelastic_large_deformation_types(void)
{
    static const char *const names[12] = {
        "CPE3", "CPE4", "CPE6", "CPE8",
        "CPS3", "CPS4", "CPS6", "CPS8",
        "CAX3", "CAX4", "CAX6", "CAX8"
    };
    static const int prescribed_nodes[12] = {
        3, 3, 3, 3, 3, 3, 3, 3, 2, 3, 5, 3
    };
    static const int prescribed_dofs[12] = {
        2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1
    };
    static const double prescribed_values[12] = {
        0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2,
        0.1, 0.1, 0.1, 0.1
    };
    char text[16384];
    char name[128];
    int type_index;

    for (type_index = 0; type_index < 12; ++type_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        const char *mesh;
        const char *section;
        const char *boundary;
        size_t used = 0;
        size_t stress_count;
        double max_stress = 0.0;
        double max_displacement;
        size_t entry;
        int status;

        if (type_index < 4) {
            mesh = nl_2d_meshes[type_index];
            section = nl_2d_sections[type_index];
            boundary = nl_2d_boundaries[type_index];
        } else if (type_index < 8) {
            int index = type_index - 4;

            mesh = nl_2d_cps_meshes[index];
            section = nl_2d_sections[index];
            boundary = nl_2d_boundaries[index];
        } else {
            int index = type_index - 4;

            mesh = nl_2d_meshes[index];
            section = nl_2d_sections[index];
            boundary = nl_2d_boundaries[index];
        }
        append_format(text, sizeof(text), &used, "%s", mesh);
        append_format(text, sizeof(text), &used,
                      "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                      "50.,0.001\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                      "*BOUNDARY\n%s"
                      "*STEP,NLGEOM\n*STATIC\n"
                      "*BOUNDARY\n"
                      "%d,%d,%d,%.17g\n"
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                      section, boundary, prescribed_nodes[type_index],
                      prescribed_dofs[type_index],
                      prescribed_dofs[type_index],
                      prescribed_values[type_index]);
        snprintf(name, sizeof(name), "nl_2d_hyper_large_%s.inp",
                 names[type_index]);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1,
                 "二维超弹性大变形应走非线性静力路径");
        max_displacement = array_max_abs_value(
            result.displacements, (size_t)model.node_count * 3);
        NL_CHECK(max_displacement >=
                     0.9 * fabs(prescribed_values[type_index]),
                 "二维超弹性大变形应达到规定位移并产生明显变形");
        NL_CHECK(result.max_free_residual < 1.0e-6,
                 "二维超弹性大变形自由方程残差应收敛");
        stress_count =
            (size_t)result.element_ip_offset[model.element_count] * 6;
        max_stress = array_max_abs_value(result.element_stress,
                                         stress_count);
        NL_CHECK(max_stress > 0.0 && isfinite(max_stress),
                 "二维超弹性大变形积分点应力应为有限非零值");
        for (entry = 0; entry < stress_count; ++entry) {
            NL_CHECK(isfinite(result.element_strain[entry]) &&
                         isfinite(result.element_stress[entry]),
                     "二维超弹性大变形应变和应力应为有限数");
        }
        if (type_index >= 4 && type_index < 8) {
            NL_CHECK(array_max_abs_value(
                         result.element_strain,
                         (size_t)result.element_ip_offset
                                 [model.element_count] *
                             6) > 0.0 &&
                         fabs(result.element_stress[2]) <=
                             1.0e-6 * fmax(1.0, max_stress),
                     "平面应力超弹性大变形应产生面外应变且 σzz≈0");
        }
        NL_CHECK(array_max_abs_value(result.reactions,
                                     (size_t)model.node_count * 3) > 0.0,
                 "二维超弹性大变形应产生非零反力");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维超弹性参考构型死载荷、增量控制和回退：压力振幅与
 * *STEP,INC=2 与 *STATIC,DIRECT 联动、INC 上限拒绝、重力与离心合力平衡，
 * 以及大压缩下自动增量回退和线搜索收敛。
 */
static void test_2d_hyperelastic_loads_increments(void)
{
    char pressure_input[8192];
    char limited_input[8192];
    char gravity_input[8192];
    char centrifugal_input[8192];
    char compression_input[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_x;
    double sum_y;
    int status;
    int i;

    snprintf(pressure_input, sizeof(pressure_input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n"
             "*STEP,NLGEOM,INC=2\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_pressure_inc.inp", pressure_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[1] - 1.0) < 1.0e-12,
             "超弹性 *STEP,INC=2 与 *STATIC,DIRECT 应完成两个固定增量");
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 20.0) < 1.0e-5,
             "超弹性死压力顶边合力应与参考构型 2*p*t 面积积分平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(replace_substring_copy(limited_input,
                                      sizeof(limited_input),
                                      pressure_input,
                                      "*STEP,NLGEOM,INC=2",
                                      "*STEP,NLGEOM,INC=1"),
               "构造超弹性 INC 上限输入失败");
    status = run_nl_case("nl_2d_hyper_inc_limit.inp", limited_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
             "二维超弹性应遵守 *STEP,INC 增量上限并明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(gravity_input, sizeof(gravity_input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_gravity.inp", gravity_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
             "二维超弹性重力总反力应等于参考体积 rho*g*V");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(centrifugal_input, sizeof(centrifugal_input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_centrifugal.inp", centrifugal_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_x = 0.0;
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_x += result.reactions[i * 3 + 0];
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                 fabs(sum_y + 0.08) < 1.0e-7,
             "二维超弹性离心死载荷总反力应等于参考体力积分的相反数");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(compression_input, sizeof(compression_input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,-1.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_large_compression.inp",
                         compression_input, &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count >= 2,
             "二维超弹性大压缩未单增量收敛时应自动回退增量");
    NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) < 1.0e-8,
             "二维超弹性大压缩最终顶边位移应达到规定值");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "二维超弹性大压缩回退收敛后残差应满足容差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维平面应力超弹性结果输出：积分点 Green-Lagrange 应变含 Ezz、
 * Cauchy 应力 σzz≈0、节点外推平均与解析值一致，以及 .dat/.frd/.sta/.cvg
 * 的位移、反力、应力、应变和增量历史块。
 */
static void test_2d_hyperelastic_output(void)
{
    char input[8192];
    char base[1024];
    char path[1100];
    const double lambda_y = 1.1;
    const double lateral =
        nl_test_neohooke_lateral_stretch(50.0, 0.001, lambda_y, 0);
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double nodal_error = 0.0;
    double scale;
    int node;
    int i;
    int status;

    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lateral;
    deformation[1][1] = lambda_y;
    deformation[2][2] = lateral;
    nl_test_neohooke_reference(50.0, 0.001,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,0.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
             "*EL PRINT,ELSET=E\nS,E\n"
             "*NODE FILE\nU,RF,ROT,NT\n"
             "*EL FILE\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_output.inp", input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 result.is_nonlinear == 1,
             "二维超弹性输出算例应完成两个增量并保存历史");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-8 &&
                 fabs(result.element_strain[2] -
                      0.5 * (lateral * lateral - 1.0)) < 1.0e-8,
             "二维平面应力超弹性积分点应变应与解析解一致");
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-6 * scale,
                 "二维平面应力超弹性积分点 Cauchy 应力应与解析解一致");
    }
    for (node = 0; node < model.node_count; ++node) {
        double difference =
            fabs(result.nodal_strain[node * 6 + 2] -
                 0.5 * (lateral * lateral - 1.0));
        double stress_difference =
            fabs(result.nodal_stress[node * 6 + 2]);

        nodal_error = fmax(nodal_error, difference);
        nodal_error = fmax(nodal_error, stress_difference);
        stress_difference =
            fabs(result.nodal_stress[node * 6 + 1] - cauchy[1]);
        nodal_error =
            fmax(nodal_error, stress_difference / fmax(1.0, scale));
    }
    NL_CHECK(nodal_error < 1.0e-6,
             "二维超弹性节点外推应变和 Cauchy 应力应与解析值一致");
    snprintf(base, sizeof(base), "%s/nl_2d_hyper_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path,
                           "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path,
                               "forces (fx,fy,fz) for set NALL") &&
                 file_contains(
                     path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "二维超弹性 DAT 应包含位移、反力、转角、温度、应力和应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "二维超弹性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "二维超弹性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "二维超弹性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维完全积分超弹性错误边界：二维超弹性与塑性/蠕变材料共存、
 * 温度场、接触/绑定组合明确报错；减缩积分二维超弹性拒绝；未启用
 * NLGEOM、D_i=0、温度相关超弹性数据和 N>3 等既有拒绝保持。
 */
static void test_2d_hyperelastic_rejections(void)
{
    static const char *const extra_materials[2] = {
        "*ELASTIC\n1000.,0.3\n*PLASTIC\n10.,0.\n20.,0.1\n",
        "*ELASTIC\n1000.,0.3\n*CREEP,LAW=NORTON\n1.e-5,1.,0.\n"
    };
    static const char *const type_names[12] = {
        "CPE3", "CPE4", "CPE6", "CPE8",
        "CPS3", "CPS4", "CPS6", "CPS8",
        "CAX3", "CAX4", "CAX6", "CAX8"
    };
    static const char *const tie_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*MATERIAL,NAME=M3\n*ELASTIC\n1000.,0.3\n"
        "*MATERIAL,NAME=H2\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M3\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=H2\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int type_index;
    int material_index;
    int status;

    for (type_index = 0; type_index < 12; ++type_index) {
        const char *mesh;
        const char *section;

        if (type_index < 4) {
            mesh = nl_2d_meshes[type_index];
            section = nl_2d_sections[type_index];
        } else if (type_index < 8) {
            int index = type_index - 4;

            mesh = nl_2d_cps_meshes[index];
            section = nl_2d_sections[index];
        } else {
            int index = type_index - 4;

            mesh = nl_2d_meshes[index];
            section = nl_2d_sections[index];
        }
        for (material_index = 0; material_index < 2; ++material_index) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                     "50.,0.001\n"
                     "*MATERIAL,NAME=P\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n1,2,2\n"
                     "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                     mesh, extra_materials[material_index], section);
            snprintf(name, sizeof(name),
                     "nl_2d_hyper_reject_%s_mat%d.inp",
                     type_names[type_index], material_index);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, "塑性或蠕变") != NULL,
                     "二维超弹性与塑性或蠕变材料组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    {
        static const char *const temperature_input =
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n"
            "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
            "50.,0.001\n*EXPANSION\n1.e-5\n"
            "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
            "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
            "*STEP,NLGEOM\n*STATIC\n"
            "*TEMPERATURE\nNALL,100.\n*END STEP\n";

        status = run_nl_case("nl_2d_hyper_reject_temperature.inp",
                             temperature_input, &model, &spec, &result,
                             &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "温度载荷") != NULL,
                 "二维超弹性与温度场组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        status = run_nl_case("nl_2d_hyper_reject_tie.inp", tie_input,
                             &model, &spec, &result, &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "接触或绑定") != NULL,
                 "二维超弹性与接触/绑定组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        static const char *const invalid_materials[4] = {
            "*HYPERELASTIC,NEO HOOKE\n50.,0.\n",
            "*HYPERELASTIC,NEO HOOKE\n50.,0.001,300.\n",
            "*HYPERELASTIC,OGDEN,N=4\n"
            "1.,2.,1.,2.,1.,2.,0.001,0.002,0.003\n",
            "*HYPERELASTIC,POLYNOMIAL,N=2\n"
            "30.,20.,1.,1.,1.,0.001,0.002,300.\n"
        };
        const char *tokens[4] = {"D1", "温度", "N 必须", "温度"};
        int invalid_index;

        for (invalid_index = 0; invalid_index < 4; ++invalid_index) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                     "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
                     "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                     nl_2d_meshes[1], invalid_materials[invalid_index]);
            snprintf(name, sizeof(name),
                     "nl_2d_hyper_reject_material%d.inp", invalid_index);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, tokens[invalid_index]) !=
                             NULL,
                     "二维超弹性应按既有规则拒绝无效参数/温度/N>3");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const no_nlgeom_input =
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n"
            "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
            "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
            "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
            "*STEP\n*STATIC\n*END STEP\n";

        status = run_nl_case("nl_2d_hyper_reject_no_nlgeom.inp",
                             no_nlgeom_input, &model, &spec, &result,
                             &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "NLGEOM") != NULL,
                 "二维超弹性未启用 *STEP,NLGEOM 应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查二维减缩超弹性单元零位移切线与等效线弹性刚度（含沙漏项）一致。
 * name：测试输入文件名；mesh：单单元网格文本；section：截面厚度行文本。
 * 无返回值；结果直接累计到测试计数。等效线弹性模量由超弹性材料在单位变形
 * 处的切线提取；同时比较两条路径的沙漏稳定刚度矩阵，确认超弹性沙漏剪切
 * 模量回退与线性静力使用相同的 K_hg，CAX8R 无沙漏项时两者均为零。
 */
static void check_2d_reduced_hyperelastic_zero_tangent(const char *name,
                                                       const char *mesh,
                                                       const char *section,
                                                       const char *hyper_material)
{
    char linear_name[160];
    char linear_text[256];
    CcxModel hyper_model;
    CcxAnalysisSpec hyper_spec;
    CcxModel linear_model;
    CcxAnalysisSpec linear_spec;
    CcxError error;
    CcxNlElementCache hyper_cache;
    CcxNlElementCache linear_cache;
    double young = 0.0;
    double poisson = 0.0;
    double u_zero[CCX_MAX_ELEMENT_DOFS];
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double k_hyper[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double k_linear[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double hg_hyper[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double hg_linear[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double max_linear = 0.0;
    double max_difference = 0.0;
    double max_hourglass = 0.0;
    double max_hourglass_difference = 0.0;
    int dof_count;
    int status;
    int i;
    int j;

    ccx_model_init(&hyper_model);
    ccx_analysis_spec_init(&hyper_spec);
    ccx_model_init(&linear_model);
    ccx_analysis_spec_init(&linear_spec);
    ccx_error_init(&error);
    status = nl_test_parse_hyper_element(
        name, mesh, section, hyper_material, &hyper_model, &hyper_spec,
        &hyper_cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_test_hyperelastic_moduli(hyper_cache.material, &young,
                                         &poisson, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(linear_text, sizeof(linear_text),
             "*ELASTIC\n%.17g,%.17g\n", young, poisson);
    snprintf(linear_name, sizeof(linear_name), "%s_linear.inp", name);
    status = nl_test_parse_hyper_element(
        linear_name, mesh, section, linear_text, &linear_model,
        &linear_spec, &linear_cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    dof_count = hyper_cache.local_dof_count;
    NL_REQUIRE(linear_cache.local_dof_count == dof_count,
               "二维减缩超弹性零切线线性对照自由度数应一致");
    memset(u_zero, 0, sizeof(u_zero));
    status = nl_solid_internal(&hyper_cache, u_zero, f_local, k_hyper,
                               NULL, NULL, NULL, NULL, NULL, NULL, 0.0,
                               0.0, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_stiffness(&linear_cache.solid,
                                 linear_cache.material, k_linear, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_hourglass_stiffness(&hyper_cache.solid,
                                           hyper_cache.material, hg_hyper,
                                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_hourglass_stiffness(&linear_cache.solid,
                                           linear_cache.material, hg_linear,
                                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            size_t index = (size_t)i * (size_t)dof_count + (size_t)j;
            double linear_value = fabs(k_linear[index]);
            double difference = fabs(k_hyper[index] - k_linear[index]);
            double hourglass_value = fabs(hg_linear[index]);
            double hourglass_difference =
                fabs(hg_hyper[index] - hg_linear[index]);

            if (linear_value > max_linear) {
                max_linear = linear_value;
            }
            if (difference > max_difference) {
                max_difference = difference;
            }
            if (hourglass_value > max_hourglass) {
                max_hourglass = hourglass_value;
            }
            if (hourglass_difference > max_hourglass_difference) {
                max_hourglass_difference = hourglass_difference;
            }
        }
    }
    NL_CHECK(max_linear > 0.0,
             "二维减缩超弹性零位移切线应非零");
    NL_CHECK(max_difference <= 1.0e-6 * fmax(1.0, max_linear),
             "二维减缩超弹性零位移切线应与等效线弹性刚度（含沙漏）一致");
    NL_CHECK(max_hourglass_difference <=
                 1.0e-8 * fmax(1.0, max_hourglass),
             "超弹性与线弹性路径的参考构型沙漏刚度应完全一致");
    if (hyper_cache.solid.type == CCX_ELEMENT_CAX8R) {
        NL_CHECK(max_hourglass == 0.0,
                 "CAX8R 2x2 减缩积分不应设置额外沙漏刚度");
    } else {
        NL_CHECK(max_hourglass > 0.0,
                 "单点减缩单元应具有非零沙漏刚度");
    }
    free(hyper_cache.local_stiffness);
    free(linear_cache.local_stiffness);
    ccx_analysis_spec_free(&linear_spec);
    ccx_model_free(&linear_model);
    ccx_analysis_spec_free(&hyper_spec);
    ccx_model_free(&hyper_model);
}

/*
 * 检查二维减缩超弹性单元在非均匀位移下的切线对称性与中心差分一致性。
 * name：测试输入文件名；mesh：单单元网格文本；section：截面厚度行文本；
 * u_local：单元局部节点位移；dof_count：自由度数量。
 * 无返回值；结果直接累计到测试计数。材料为 Neo-Hooke，平面应力 CPS4R
 * 切线包含面外缩聚，单点单元切线还包含常值沙漏刚度。
 */
static void check_2d_reduced_hyperelastic_tangent(
    const char *name, const char *mesh, const char *section,
    const double *u_local, int dof_count)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double f_local[CCX_MAX_ELEMENT_DOFS];
    double k_local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double f_plus[CCX_MAX_ELEMENT_DOFS];
    double f_minus[CCX_MAX_ELEMENT_DOFS];
    double perturbed[CCX_MAX_ELEMENT_DOFS];
    double max_stiffness = 0.0;
    double step = 1.0e-7;
    int status;
    int i;
    int j;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = nl_test_parse_hyper_element(
        name, mesh, section, nl_hyperelastic_material_texts[0], &model,
        &spec, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(cache.local_dof_count == dof_count,
               "二维减缩超弹性单元自由度数应与测试数组一致");
    status = nl_solid_internal(&cache, u_local, f_local, k_local, NULL,
                               NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                               &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            max_stiffness =
                fmax(max_stiffness,
                     fabs(k_local[(size_t)i * (size_t)dof_count +
                                  (size_t)j]));
        }
    }
    NL_CHECK(max_stiffness > 0.0,
             "二维减缩超弹性大变形切线应为非零");
    for (i = 0; i < dof_count; ++i) {
        for (j = i + 1; j < dof_count; ++j) {
            NL_CHECK(
                fabs(k_local[(size_t)i * (size_t)dof_count + (size_t)j] -
                     k_local[(size_t)j * (size_t)dof_count + (size_t)i]) <=
                    1.0e-6 * fmax(1.0, max_stiffness),
                "二维减缩超弹性切线应保持对称");
        }
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] += step;
        status = nl_solid_internal(&cache, perturbed, f_plus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memcpy(perturbed, u_local,
               (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = nl_solid_internal(&cache, perturbed, f_minus, NULL, NULL,
                                   NULL, NULL, NULL, NULL, NULL, 0.0, 0.0,
                                   &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double derivative = (f_plus[i] - f_minus[i]) / (2.0 * step);
            NL_CHECK(
                fabs(derivative -
                     k_local[(size_t)i * (size_t)dof_count + (size_t)j]) <=
                    2.0e-3 * fmax(1.0, max_stiffness),
                "二维减缩超弹性切线应与内力中心差分一致");
        }
    }
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试四种二维减缩积分单元 CPS4R/CPE4R/CAX4R/CAX8R 的超弹性正例与
 * 小应变极限：小载荷 Neo-Hooke 结果与等效线弹性（减缩）、等效线弹性
 * StVK 几何非线性（阶段33至阶段35路径）比较位移、反力、积分点应力和
 * Green-Lagrange 应变，并核对积分点数量（单点 1、CAX8R 为 4）和平面
 * 应力 σzz≈0。
 */
static void test_2d_reduced_hyperelastic_types(void)
{
    static const int expected_points[4] = {1, 1, 1, 4};
    char hyper_input[8192];
    char linear_input[8192];
    char stvk_input[8192];
    char linear_material[256];
    char name[160];
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    const char *hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    int type_index;
    int status;

    for (type_index = 0; type_index < 4; ++type_index) {
        CcxModel hyper_model;
        CcxAnalysisSpec hyper_spec;
        CcxStaticResult hyper_result;
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxModel stvk_model;
        CcxAnalysisSpec stvk_spec;
        CcxStaticResult stvk_result;
        CcxError error;
        char load_text[128];
        char section_text[128];
        double young = 0.0;
        double poisson = 0.0;
        size_t dof_count;
        size_t stress_count;
        double scale;
        double difference;

        snprintf(load_text, sizeof(load_text), "*CLOAD\n%s",
                 nl_2d_reduced_loads[type_index]);
        snprintf(section_text, sizeof(section_text),
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s",
                 nl_2d_reduced_sections[type_index]);
        NL_REQUIRE(build_2d_nl_case_text(
                       hyper_input, sizeof(hyper_input),
                       nl_2d_reduced_meshes[type_index], NULL, NULL,
                       hyper_material, section_text,
                       nl_2d_reduced_boundaries[type_index], "", ",NLGEOM",
                       "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维减缩超弹性小载荷输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hyper_type_%s.inp",
                 nl_2d_reduced_type_names[type_index]);
        status = run_nl_case(name, hyper_input, &hyper_model, &hyper_spec,
                             &hyper_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(hyper_result.is_nonlinear == 1,
                 "二维减缩超弹性应走非线性静力路径");
        NL_CHECK(hyper_result.element_ip_count[0] ==
                     expected_points[type_index],
                 "二维减缩超弹性积分点数量应与减缩规则一致");
        NL_CHECK(hyper_result.max_free_residual < 1.0e-5,
                 "二维减缩超弹性小载荷应满足收敛容差");
        status = nl_test_hyperelastic_moduli(&hyper_model.materials[0],
                                             &young, &poisson, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(linear_material, sizeof(linear_material),
                 "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                 poisson);
        NL_REQUIRE(build_2d_nl_case_text(
                       linear_input, sizeof(linear_input),
                       nl_2d_reduced_meshes[type_index], NULL, NULL,
                       linear_material, section_text,
                       nl_2d_reduced_boundaries[type_index], "", "",
                       "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维减缩等效线弹性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hyper_type_%s_lin.inp",
                 nl_2d_reduced_type_names[type_index]);
        status = run_nl_case(name, linear_input, &linear_model,
                             &linear_spec, &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(build_2d_nl_case_text(
                       stvk_input, sizeof(stvk_input),
                       nl_2d_reduced_meshes[type_index], NULL, NULL,
                       linear_material, section_text,
                       nl_2d_reduced_boundaries[type_index], "",
                       ",NLGEOM", "*STATIC\n1.,1.\n", "", load_text,
                       print_text),
                   "构造二维减缩等效线弹性 StVK 输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hyper_type_%s_stvk.inp",
                 nl_2d_reduced_type_names[type_index]);
        status = run_nl_case(name, stvk_input, &stvk_model, &stvk_spec,
                             &stvk_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        dof_count = (size_t)hyper_model.node_count * 3;
        stress_count =
            (size_t)hyper_result.element_ip_offset[hyper_model.element_count] *
            6;
        scale = fmax(array_max_abs_value(hyper_result.displacements,
                                         dof_count),
                     1.0e-12);
        NL_CHECK(scale > 1.0e-9,
                 "二维减缩超弹性小载荷应产生非零位移");
        difference = array_max_abs_difference(
            linear_result.displacements, hyper_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "二维减缩超弹性小载荷位移应与等效线弹性一致");
        difference = array_max_abs_difference(
            linear_result.displacements, stvk_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "二维减缩超弹性小载荷位移应与线弹性 StVK 一致");
        scale = fmax(array_max_abs_value(hyper_result.reactions,
                                         dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, hyper_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "二维减缩超弹性小载荷反力应与等效线弹性一致");
        scale = array_max_abs_value(hyper_result.element_stress,
                                    stress_count);
        NL_CHECK(scale > 0.0 && isfinite(scale),
                 "二维减缩超弹性积分点应力应为有限非零值");
        if (type_index == 0) {
            size_t point_index;
            double max_zz = 0.0;

            for (point_index = 0;
                 point_index < stress_count / 6; ++point_index) {
                max_zz =
                    fmax(max_zz,
                         fabs(hyper_result.element_stress[point_index * 6 +
                                                          2]));
            }
            NL_CHECK(max_zz <= 1.0e-6 * fmax(1.0, scale),
                     "CPS4R 平面应力超弹性 σzz 应近似为零");
        }
        ccx_static_result_free(&stvk_result);
        ccx_analysis_spec_free(&stvk_spec);
        ccx_model_free(&stvk_model);
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&hyper_result);
        ccx_analysis_spec_free(&hyper_spec);
        ccx_model_free(&hyper_model);
    }
}

/*
 * 测试全部 13 种可压缩超弹性材料定义在四种二维减缩积分单元上的小应变
 * 极限：由单位变形切线提取等效 E、nu，再与相同网格和载荷的线弹性结果
 * 比较位移和反力，并检查平面应力 CPS4R 的 σzz 近似为零。
 */
static void test_2d_reduced_hyperelastic_models(void)
{
    static const int expected_points[4] = {1, 1, 1, 4};
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    char hyper_material[512];
    char linear_material[256];
    char hyper_input[8192];
    char linear_input[8192];
    char name[160];
    size_t material_index;
    int type_index;
    int status;

    for (material_index = 0;
         material_index <
         sizeof(nl_hyperelastic_material_texts) /
             sizeof(nl_hyperelastic_material_texts[0]);
         ++material_index) {
        for (type_index = 0; type_index < 4; ++type_index) {
            CcxModel hyper_model;
            CcxAnalysisSpec hyper_spec;
            CcxStaticResult hyper_result;
            CcxModel linear_model;
            CcxAnalysisSpec linear_spec;
            CcxStaticResult linear_result;
            CcxError error;
            char load_text[128];
            char section_text[128];
            double young = 0.0;
            double poisson = 0.0;
            size_t dof_count;
            size_t stress_count;
            double scale;
            double difference;

            snprintf(hyper_material, sizeof(hyper_material),
                     "*MATERIAL,NAME=M\n%s",
                     nl_hyperelastic_material_texts[material_index]);
            snprintf(section_text, sizeof(section_text),
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s",
                     nl_2d_reduced_sections[type_index]);
            snprintf(load_text, sizeof(load_text), "*CLOAD\n%s",
                     nl_2d_reduced_loads[type_index]);
            NL_REQUIRE(build_2d_nl_case_text(
                           hyper_input, sizeof(hyper_input),
                           nl_2d_reduced_meshes[type_index], NULL, NULL,
                           hyper_material, section_text,
                           nl_2d_reduced_boundaries[type_index], "",
                           ",NLGEOM", "*STATIC\n1.,1.\n", "", load_text,
                           print_text),
                       "构造多模型二维减缩超弹性输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_model%zu_type%d.inp",
                     material_index, type_index);
            status = run_nl_case(name, hyper_input, &hyper_model,
                                 &hyper_spec, &hyper_result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(hyper_result.is_nonlinear == 1 &&
                         hyper_result.element_ip_count[0] ==
                             expected_points[type_index],
                     "多模型二维减缩超弹性应走非线性路径并保持减缩积分点数");
            status = nl_test_hyperelastic_moduli(
                &hyper_model.materials[0], &young, &poisson, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            snprintf(linear_material, sizeof(linear_material),
                     "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                     poisson);
            NL_REQUIRE(build_2d_nl_case_text(
                           linear_input, sizeof(linear_input),
                           nl_2d_reduced_meshes[type_index], NULL, NULL,
                           linear_material, section_text,
                           nl_2d_reduced_boundaries[type_index], "", "",
                           "*STATIC\n1.,1.\n", "", load_text, print_text),
                       "构造多模型二维减缩等效线弹性输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_model%zu_type%d_lin.inp",
                     material_index, type_index);
            status = run_nl_case(name, linear_input, &linear_model,
                                 &linear_spec, &linear_result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            dof_count = (size_t)hyper_model.node_count * 3;
            stress_count =
                (size_t)hyper_result
                    .element_ip_offset[hyper_model.element_count] *
                6;
            scale = fmax(array_max_abs_value(
                             linear_result.displacements, dof_count),
                         1.0e-12);
            NL_CHECK(scale > 1.0e-9,
                     "多模型二维减缩超弹性小载荷应产生非零位移");
            difference = array_max_abs_difference(
                linear_result.displacements, hyper_result.displacements,
                dof_count);
            NL_CHECK(difference <= 2.0e-3 * scale + 1.0e-12,
                     "多模型二维减缩超弹性小载荷位移应与等效线弹性一致");
            scale = fmax(array_max_abs_value(
                             linear_result.reactions, dof_count),
                         1.0e-12);
            difference = array_max_abs_difference(
                linear_result.reactions, hyper_result.reactions,
                dof_count);
            NL_CHECK(difference <= 2.0e-3 * scale + 1.0e-12,
                     "多模型二维减缩超弹性小载荷反力应与等效线弹性一致");
            scale = array_max_abs_value(hyper_result.element_stress,
                                        stress_count);
            NL_CHECK(scale > 0.0 && isfinite(scale),
                     "多模型二维减缩超弹性应力应为有限非零值");
            if (type_index == 0) {
                size_t point_index;
                double max_zz = 0.0;

                for (point_index = 0;
                     point_index < stress_count / 6; ++point_index) {
                    max_zz = fmax(
                        max_zz,
                        fabs(hyper_result.element_stress
                                 [point_index * 6 + 2]));
                }
                NL_CHECK(max_zz <= 1.0e-6 * fmax(1.0, scale),
                         "多模型 CPS4R 平面应力超弹性 σzz 应近似为零");
            }
            ccx_static_result_free(&linear_result);
            ccx_analysis_spec_free(&linear_spec);
            ccx_model_free(&linear_model);
            ccx_static_result_free(&hyper_result);
            ccx_analysis_spec_free(&hyper_spec);
            ccx_model_free(&hyper_model);
        }
    }
}

/*
 * 测试二维减缩超弹性与同构完全积分单元在均匀大变形下的—致性：对
 * CPS4R/CPS4、CPE4R/CPE4、CAX4R/CAX4、CAX8R/CAX8 施加相同均质
 * 变形位移场，直接调用单元接口比较积分点 Green-Lagrange 应变、Cauchy
 * 应力以及单元内力；单点减缩单元的沙漏项在均匀线性位移场下应为零，
 * 因而与阶段37完全积分结果一致。
 */
static void test_2d_reduced_hyperelastic_uniform_consistency(void)
{
    static const char *const type_names[4][2] = {
        {"CPS4R", "CPS4"}, {"CPE4R", "CPE4"},
        {"CAX4R", "CAX4"}, {"CAX8R", "CAX8"}
    };
    static const int expected_reduced_points[4] = {1, 1, 1, 4};
    const char *full_meshes[4] = {
        nl_2d_cps_meshes[1], nl_2d_meshes[1], nl_2d_meshes[5],
        nl_2d_meshes[7]
    };
    static const char *const full_sections[4] = {
        "1.\n", "1.\n", "", ""
    };
    char name_reduced[160];
    char name_full[160];
    int type_index;

    for (type_index = 0; type_index < 4; ++type_index) {
        CcxModel reduced_model;
        CcxAnalysisSpec reduced_spec;
        CcxModel full_model;
        CcxAnalysisSpec full_spec;
        CcxError error;
        CcxNlElementCache reduced_cache;
        CcxNlElementCache full_cache;
        double u_reduced[CCX_MAX_ELEMENT_DOFS];
        double u_full[CCX_MAX_ELEMENT_DOFS];
        double f_reduced[CCX_MAX_ELEMENT_DOFS];
        double f_full[CCX_MAX_ELEMENT_DOFS];
        CcxSolidPointResult reduced_points[4];
        CcxSolidPointResult full_points[9];
        int reduced_point_count = 0;
        int full_point_count = 0;
        int reduced_dofs;
        int full_dofs;
        int node;
        int point;
        int component;
        int status;
        double max_force = 0.0;
        double max_force_difference = 0.0;

        ccx_model_init(&reduced_model);
        ccx_analysis_spec_init(&reduced_spec);
        ccx_model_init(&full_model);
        ccx_analysis_spec_init(&full_spec);
        ccx_error_init(&error);
        snprintf(name_reduced, sizeof(name_reduced),
                 "nl_2d_red_hyper_uniform_%s.inp",
                 type_names[type_index][0]);
        snprintf(name_full, sizeof(name_full),
                 "nl_2d_red_hyper_uniform_%s.inp",
                 type_names[type_index][1]);
        status = nl_test_parse_hyper_element(
            name_reduced, nl_2d_reduced_meshes[type_index],
            nl_2d_reduced_sections[type_index],
            nl_hyperelastic_material_texts[0], &reduced_model,
            &reduced_spec, &reduced_cache, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        status = nl_test_parse_hyper_element(
            name_full, full_meshes[type_index],
            full_sections[type_index], nl_hyperelastic_material_texts[0],
            &full_model, &full_spec, &full_cache, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        reduced_dofs = reduced_cache.local_dof_count;
        full_dofs = full_cache.local_dof_count;
        NL_REQUIRE(reduced_dofs == full_dofs,
                   "同构二维减缩与完全积分单元自由度数应一致");
        for (node = 0; node < reduced_cache.node_count; ++node) {
            double x = reduced_cache.reference_coordinates[node][0];
            double y = reduced_cache.reference_coordinates[node][1];

            if (type_index < 2) {
                u_reduced[node * 2] = 0.05 * x + 0.04 * y;
                u_reduced[node * 2 + 1] = -0.02 * y;
                u_full[node * 2] = 0.05 * x + 0.04 * y;
                u_full[node * 2 + 1] = -0.02 * y;
            } else {
                u_reduced[node * 2] = 0.1 * x;
                u_reduced[node * 2 + 1] = 0.05 * y;
                u_full[node * 2] = 0.1 * x;
                u_full[node * 2 + 1] = 0.05 * y;
            }
        }
        status = nl_solid_internal(
            &reduced_cache, u_reduced, f_reduced, NULL, reduced_points,
            &reduced_point_count, NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        status = nl_solid_internal(
            &full_cache, u_full, f_full, NULL, full_points,
            &full_point_count, NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(reduced_point_count ==
                     expected_reduced_points[type_index],
                 "同构对比中二维减缩单元积分点数量应保持不变");
        NL_REQUIRE(full_point_count >= 1, "完全积分单元应返回积分点结果");
        for (point = 0; point < reduced_point_count; ++point) {
            NL_CHECK(fabs(reduced_points[point].strain[0] -
                          full_points[0].strain[0]) < 1.0e-8 &&
                         fabs(reduced_points[point].strain[1] -
                              full_points[0].strain[1]) < 1.0e-8 &&
                         fabs(reduced_points[point].strain[2] -
                              full_points[0].strain[2]) < 1.0e-8 &&
                         fabs(reduced_points[point].strain[3] -
                              full_points[0].strain[3]) < 1.0e-8,
                     "均匀场下二维减缩超弹性应变应与完全积分一致");
            for (component = 0; component < 6; ++component) {
                double scale = fmax(1.0,
                                    fabs(full_points[0].stress[component]));
                NL_CHECK(fabs(reduced_points[point].stress[component] -
                              full_points[0].stress[component]) <=
                             1.0e-7 * scale,
                         "均匀场下二维减缩超弹性 Cauchy 应力应与完全积分一致");
            }
        }
        for (node = 0; node < reduced_dofs; ++node) {
            double reference = fabs(f_full[node]);
            double difference =
                fabs(f_reduced[node] - f_full[node]);
            if (reference > max_force) {
                max_force = reference;
            }
            if (difference > max_force_difference) {
                max_force_difference = difference;
            }
        }
        NL_CHECK(max_force > 0.0,
                 "均匀场下二维超弹性单元内力应非零");
        if (type_index < 2) {
            NL_CHECK(max_force_difference <= 1.0e-7 * max_force,
                     "均匀场下平面二维减缩超弹性内力应与完全积分一致"
                     "（沙漏项为零）");
        }
        free(reduced_cache.local_stiffness);
        free(full_cache.local_stiffness);
        ccx_analysis_spec_free(&full_spec);
        ccx_model_free(&full_model);
        ccx_analysis_spec_free(&reduced_spec);
        ccx_model_free(&reduced_model);
    }
}

/*
 * 测试二维减缩超弹性沙漏稳定：单点单元零位移切线与等效线弹性（含沙漏）
 * 一致、超弹性与线弹性路径的参考构型沙漏刚度 K_hg 完全相同、纯沙漏模态
 * 非线性内力等于 K_hg*u、沙漏刚度对刚体平移和常应变场零作用、CAX4R
 * 径向沙漏能量含环向项贡献、非均匀位移下切线对称且与中心差分一致，
 * 以及畸变网格小载荷超弹性与线弹性结果一致；CAX8R 为 2x2 四点积分，
 * 无额外沙漏刚度。
 */
static void test_2d_reduced_hyperelastic_hourglass(void)
{
    static const char *const names[4] = {
        "nl_2d_red_hyper_hg_cps4r.inp",
        "nl_2d_red_hyper_hg_cpe4r.inp",
        "nl_2d_red_hyper_hg_cax4r.inp",
        "nl_2d_red_hyper_hg_cax8r.inp"
    };
    static const double plane_u[8] = {
        0.02, -0.01, 0.12, 0.03, 0.08, 0.10, -0.03, 0.05
    };
    static const double axisym_u[8] = {
        0.03, 0.0, 0.10, 0.01, 0.12, 0.08, 0.04, 0.06
    };
    static const double cax8r_u[16] = {
        0.0, 0.0, 0.04, -0.005, 0.065, 0.055, 0.015, 0.06,
        0.02, -0.00375, 0.0525, 0.025, 0.04, 0.05625, 0.0075, 0.03
    };
    static const char *const distorted_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1.2,0.08\n3,0.92,1.12\n4,-0.06,0.9\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
        "*NSET,NSET=RIGHT\n2,3\n";
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n";
    char text[8192];
    char linear_material[256];
    int type_index;
    int status;

    for (type_index = 0; type_index < 4; ++type_index) {
        check_2d_reduced_hyperelastic_zero_tangent(
            names[type_index], nl_2d_reduced_meshes[type_index],
            nl_2d_reduced_sections[type_index],
            nl_hyperelastic_material_texts[0]);
        check_2d_reduced_hyperelastic_zero_tangent(
            names[type_index], nl_2d_reduced_meshes[type_index],
            nl_2d_reduced_sections[type_index],
            nl_hyperelastic_material_texts[13]);
    }
    check_2d_reduced_hyperelastic_tangent(
        "nl_2d_red_hyper_tan_cps4r.inp", nl_2d_reduced_meshes[0],
        nl_2d_reduced_sections[0], plane_u, 8);
    check_2d_reduced_hyperelastic_tangent(
        "nl_2d_red_hyper_tan_cpe4r.inp", nl_2d_reduced_meshes[1],
        nl_2d_reduced_sections[1], plane_u, 8);
    check_2d_reduced_hyperelastic_tangent(
        "nl_2d_red_hyper_tan_cax4r.inp", nl_2d_reduced_meshes[2],
        nl_2d_reduced_sections[2], axisym_u, 8);
    check_2d_reduced_hyperelastic_tangent(
        "nl_2d_red_hyper_tan_cax8r.inp", nl_2d_reduced_meshes[3],
        nl_2d_reduced_sections[3], cax8r_u, 16);

    for (type_index = 0; type_index < 3; ++type_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxError error;
        CcxNlElementCache cache;
        double hourglass[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double product[CCX_MAX_ELEMENT_DOFS];
        double f_local[CCX_MAX_ELEMENT_DOFS];
        double translation[CCX_MAX_ELEMENT_DOFS];
        double linear_field[CCX_MAX_ELEMENT_DOFS];
        double max_entry = 0.0;
        double max_residual = 0.0;
        double max_force = 0.0;
        double max_force_difference = 0.0;
        double energy_radial = 0.0;
        double energy_axial = 0.0;
        int dof_count;
        int i;
        int j;
        int node;

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = nl_test_parse_hyper_element(
            names[type_index], nl_2d_reduced_meshes[type_index],
            nl_2d_reduced_sections[type_index],
            nl_hyperelastic_material_texts[0], &model, &spec, &cache,
            &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        dof_count = cache.local_dof_count;
        NL_REQUIRE(dof_count == 8,
                   "二维单点减缩超弹性单元自由度数应为 8");
        status = ccx_solid_hourglass_stiffness(&cache.solid,
                                               cache.material, hourglass,
                                               &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value =
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j];
                if (fabs(value) > max_entry) {
                    max_entry = fabs(value);
                }
                if (fabs(value -
                         hourglass[(size_t)j * (size_t)dof_count +
                                   (size_t)i]) > max_residual) {
                    max_residual =
                        fabs(value -
                             hourglass[(size_t)j * (size_t)dof_count +
                                       (size_t)i]);
                }
            }
        }
        NL_CHECK(max_entry > 0.0 &&
                     max_residual <= 1.0e-12 * max_entry,
                 "二维减缩超弹性沙漏刚度应非零且对称");
        for (i = 0; i < dof_count; ++i) {
            translation[i] = 1.0;
        }
        max_residual = 0.0;
        for (i = 0; i < dof_count; ++i) {
            product[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product[i] +=
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                    translation[j];
            }
            max_residual = fmax(max_residual, fabs(product[i]));
        }
        NL_CHECK(max_residual <= 1.0e-10 * max_entry,
                 "超弹性沙漏刚度不应作用于刚体平移");
        for (node = 0; node < cache.node_count; ++node) {
            linear_field[node * 2] =
                0.002 * cache.reference_coordinates[node][0] +
                0.0004 * cache.reference_coordinates[node][1];
            linear_field[node * 2 + 1] =
                -0.0005 * cache.reference_coordinates[node][0] +
                0.001 * cache.reference_coordinates[node][1];
        }
        max_residual = 0.0;
        for (i = 0; i < dof_count; ++i) {
            product[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product[i] +=
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                    linear_field[j];
            }
            max_residual = fmax(max_residual, fabs(product[i]));
        }
        NL_CHECK(max_residual <= 1.0e-10 * max_entry,
                 "超弹性沙漏刚度不应作用于常应变线性场");
        for (node = 0; node < 4; ++node) {
            displacement[node * 2] =
                ((node % 2 == 0) ? 1.0e-7 : -1.0e-7);
            displacement[node * 2 + 1] = 0.0;
        }
        for (i = 0; i < dof_count; ++i) {
            product[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product[i] +=
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                    displacement[j];
            }
        }
        status = nl_solid_internal(&cache, displacement, f_local, NULL,
                                   NULL, NULL, NULL, NULL, NULL, NULL, 0.0,
                                   0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double difference = fabs(f_local[i] - product[i]);
            max_force = fmax(max_force, fabs(product[i]));
            max_force_difference = fmax(max_force_difference, difference);
        }
        NL_CHECK(max_force > 0.0 &&
                     max_force_difference <= 1.0e-9 * fmax(1.0, max_force),
                 "纯沙漏模态下二维减缩超弹性内力应等于 K_hg*u");
        if (type_index == 2) {
            memset(displacement, 0, sizeof(displacement));
            for (node = 0; node < 4; ++node) {
                displacement[node * 2] =
                    ((node % 2 == 0) ? 1.0 : -1.0);
            }
            for (i = 0; i < dof_count; ++i) {
                product[i] = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    product[i] +=
                        hourglass[(size_t)i * (size_t)dof_count +
                                  (size_t)j] *
                        displacement[j];
                }
                energy_radial += displacement[i] * product[i];
            }
            memset(displacement, 0, sizeof(displacement));
            for (node = 0; node < 4; ++node) {
                displacement[node * 2 + 1] =
                    ((node % 2 == 0) ? 1.0 : -1.0);
            }
            for (i = 0; i < dof_count; ++i) {
                product[i] = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    product[i] +=
                        hourglass[(size_t)i * (size_t)dof_count +
                                  (size_t)j] *
                        displacement[j];
                }
                energy_axial += displacement[i] * product[i];
            }
            NL_CHECK(energy_radial > energy_axial && energy_axial > 0.0,
                     "CAX4R 超弹性沙漏径向能量应含环向 u_r/r 项且大于轴向");
        }
        free(cache.local_stiffness);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        CcxModel hyper_model;
        CcxAnalysisSpec hyper_spec;
        CcxStaticResult hyper_result;
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxError error;
        double young = 0.0;
        double poisson = 0.0;
        size_t dof_count;
        double scale;
        double difference;

        NL_REQUIRE(build_2d_nl_case_text(
                       text, sizeof(text), distorted_mesh, NULL, NULL,
                       "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                       "50.,0.001\n",
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n1.,1.\n", "", "*CLOAD\n3,2,1.e-3\n",
                       print_text),
                   "构造畸变网格二维减缩超弹性输入失败");
        status = run_nl_case("nl_2d_red_hyper_distorted.inp", text,
                             &hyper_model, &hyper_spec, &hyper_result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(hyper_result.is_nonlinear == 1 &&
                     hyper_result.element_ip_count[0] == 1,
                 "畸变网格 CPS4R 超弹性应使用单点积分并收敛");
        status = nl_test_hyperelastic_moduli(&hyper_model.materials[0],
                                             &young, &poisson, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(linear_material, sizeof(linear_material),
                 "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                 poisson);
        NL_REQUIRE(build_2d_nl_case_text(
                       text, sizeof(text), distorted_mesh, NULL, NULL,
                       linear_material,
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", "",
                       "*STATIC\n1.,1.\n", "", "*CLOAD\n3,2,1.e-3\n",
                       print_text),
                   "构造畸变网格等效线弹性输入失败");
        status = run_nl_case("nl_2d_red_hyper_distorted_lin.inp", text,
                             &linear_model, &linear_spec, &linear_result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        dof_count = (size_t)hyper_model.node_count * 3;
        scale = fmax(array_max_abs_value(hyper_result.displacements,
                                         dof_count),
                     1.0e-12);
        NL_CHECK(scale > 1.0e-9,
                 "畸变网格二维减缩超弹性应产生非零位移");
        difference = array_max_abs_difference(
            linear_result.displacements, hyper_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "畸变网格二维减缩超弹性小载荷位移应与线弹性一致");
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&hyper_result);
        ccx_analysis_spec_free(&hyper_spec);
        ccx_model_free(&hyper_model);
    }
}

/*
 * 测试二维减缩超弹性解析与大变形：CPE4R 平面应变双轴/单轴/简单剪切、
 * CPS4R 平面应力单轴有限变形、CAX4R/CAX8R 轴对称均匀拉伸的
 * Green-Lagrange 应变、Cauchy 应力、厚度伸长和反力虚功恒等式；
 * 参考应力由测试内独立 Neo-Hooke 解析公式计算。
 */
static void test_2d_reduced_hyperelastic_analytical(void)
{
    const double c10 = 50.0;
    const double d1 = 0.001;
    const double pi = 3.14159265358979323846;
    char cpe4r_mesh[4096];
    char cps4r_mesh[4096];
    char input[16384];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    double scale;
    double lambda_x;
    double lambda_y;
    double lateral;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    int status;
    int i;

    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");

    /* CPE4R 平面应变双轴。 */
    lambda_x = 1.075;
    lambda_y = 0.95;
    NL_REQUIRE(build_2d_nl_case_text(
                   input, sizeof(input), cpe4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                   "50.,0.001\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF\n"
                   "*EL PRINT,ELSET=E\nS,E\n"),
               "构造 CPE4R 双轴输入失败");
    status = run_nl_case("nl_2d_red_hyper_cpe4r_biaxial.inp", input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.element_ip_count[0] == 1,
             "CPE4R 超弹性应保持单点积分");
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lambda_x;
    deformation[1][1] = lambda_y;
    deformation[2][2] = 1.0;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lambda_x * lambda_x - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[1] -
                      0.5 * (lambda_y * lambda_y - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-9,
             "CPE4R 双轴 Green-Lagrange 应变应与解析解一致");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "CPE4R 双轴 Cauchy 应力应与解析解一致");
    }
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lambda_x * second_piola[0] * 2.0;
    NL_CHECK(fabs(sum_right - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)) &&
                 fabs(sum_left + expected) <
                     1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴左右边界反力应与 λx*Sxx*H*t 平衡");
    expected = lambda_y * second_piola[1] * 2.0;
    NL_CHECK(fabs(sum_top - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴顶边反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "CPE4R 双轴自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPE4R 平面应变单轴横向自由。 */
    lambda_y = 1.1;
    NL_REQUIRE(build_2d_nl_case_text(
                   input, sizeof(input), cpe4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                   "50.,0.001\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,0.2\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF\n"
                   "*EL PRINT,ELSET=E\nS,E\n"),
               "构造 CPE4R 单轴输入失败");
    status = run_nl_case("nl_2d_red_hyper_cpe4r_uniaxial.inp", input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    lateral = nl_test_neohooke_lateral_stretch(c10, d1, lambda_y, 1);
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lateral;
    deformation[1][1] = lambda_y;
    deformation[2][2] = 1.0;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (lateral - 1.0) * 2.0) < 1.0e-9,
             "CPE4R 单轴横向自由位移应与解析横向伸长一致");
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lateral * lateral - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12,
             "CPE4R 单轴 Green-Lagrange 应变应与解析解一致");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "CPE4R 单轴 Cauchy 应力应与解析解一致");
    }
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-7,
             "CPE4R 单轴自由侧边 x 反力应为零");
    expected = lambda_y * second_piola[1] * 2.0;
    NL_CHECK(fabs(sum_top - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 单轴顶边反力应与解析解一致");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "CPE4R 单轴自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPE4R 平面应变简单剪切。 */
    {
        char shear_input[16384];
        size_t used = 0;
        const double gamma = 0.2;
        int node;
        int row;
        int column;

        append_format(shear_input, sizeof(shear_input), &used, "%s",
                      cpe4r_mesh);
        append_format(shear_input, sizeof(shear_input), &used,
                      "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                      "50.,0.001\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                      "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                      "*BOUNDARY\n");
        for (row = 0; row < 3; ++row) {
            for (column = 0; column < 3; ++column) {
                double ux = gamma * (double)row;

                node = row * 3 + column + 1;
                if (node == 5) {
                    continue;
                }
                append_format(shear_input, sizeof(shear_input), &used,
                              "%d,1,1,%.12f\n%d,2,2,0.\n", node, ux,
                              node);
            }
        }
        append_format(shear_input, sizeof(shear_input), &used,
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n");
        status = run_nl_case("nl_2d_red_hyper_cpe4r_shear.inp",
                             shear_input, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memset(deformation, 0, sizeof(deformation));
        deformation[0][0] = 1.0;
        deformation[0][1] = gamma;
        deformation[1][1] = 1.0;
        deformation[2][2] = 1.0;
        nl_test_neohooke_reference(c10, d1,
                                   (const double (*)[3])deformation,
                                   second_piola, cauchy);
        NL_CHECK(fabs(result.element_strain[0]) < 1.0e-10 &&
                     fabs(result.element_strain[1] -
                          0.5 * gamma * gamma) < 1.0e-10 &&
                     fabs(result.element_strain[3] - gamma) < 1.0e-10,
                 "CPE4R 简单剪切 Green-Lagrange 应变应与解析解一致");
        scale = 1.0;
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(cauchy[i]));
        }
        for (i = 0; i < 6; ++i) {
            NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                         1.0e-7 * scale,
                     "CPE4R 简单剪切 Cauchy 应力应与解析解一致");
        }
        NL_CHECK(result.max_free_residual < 1.0e-8,
                 "CPE4R 简单剪切残差应收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* CPS4R 平面应力单轴有限变形：逐伸长运行规定顶边位移。 */
    {
        static const double stretches[3] = {0.9, 1.1, 1.3};
        int level;

        for (level = 0; level < 3; ++level) {
            char top_boundary[128];

            lambda_y = stretches[level];
            snprintf(top_boundary, sizeof(top_boundary),
                     "*BOUNDARY\nTOP,2,2,%.17g\n",
                     (lambda_y - 1.0) * 2.0);
            NL_REQUIRE(build_2d_nl_case_text(
                           input, sizeof(input), cps4r_mesh, NULL, NULL,
                           "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                           "50.,0.001\n",
                           "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                           "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                           "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                           top_boundary, "",
                           "*NODE PRINT,NSET=NALL\nU,RF\n"
                           "*EL PRINT,ELSET=E\nS,E\n"),
                       "构造 CPS4R 单轴输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_cps4r_uniaxial_%d.inp", level);
            status = run_nl_case(name, input, &model, &spec, &result,
                                 &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(result.element_ip_count[0] == 1,
                     "CPS4R 超弹性应保持单点积分");
            lateral =
                nl_test_neohooke_lateral_stretch(c10, d1, lambda_y, 0);
            memset(deformation, 0, sizeof(deformation));
            deformation[0][0] = lateral;
            deformation[1][1] = lambda_y;
            deformation[2][2] = lateral;
            nl_test_neohooke_reference(c10, d1,
                                       (const double (*)[3])deformation,
                                       second_piola, cauchy);
            NL_CHECK(fabs(result.element_strain[0] -
                          0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                         fabs(result.element_strain[1] -
                              0.5 * (lambda_y * lambda_y - 1.0)) <
                             1.0e-8 &&
                         fabs(result.element_strain[2] -
                              0.5 * (lateral * lateral - 1.0)) < 1.0e-8,
                     "CPS4R 单轴 Green-Lagrange 应变应含 Szz=0 确定的 Ezz");
            scale = 1.0;
            for (i = 0; i < 6; ++i) {
                scale = fmax(scale, fabs(cauchy[i]));
            }
            for (i = 0; i < 6; ++i) {
                NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                             1.0e-6 * scale,
                         "CPS4R 单轴 Cauchy 应力应与解析解一致");
            }
            NL_CHECK(fabs(result.element_stress[2]) <= 1.0e-6 * scale,
                     "CPS4R 平面应力超弹性 σzz 应约为零");
            NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                          (lateral - 1.0) * 2.0) < 1.0e-8,
                     "CPS4R 单轴横向位移应与解析 λz 一致");
            NL_CHECK(fabs(1.0 + 2.0 * result.element_strain[2] -
                          lateral * lateral) < 1.0e-9 &&
                         lateral > 0.0,
                     "CPS4R 厚度伸长应满足 λz=sqrt(1+2*Ezz)");
            sum_right = 0.0;
            sum_top = 0.0;
            for (i = 0; i < 3; ++i) {
                sum_right +=
                    result.reactions[(right_nodes[i] - 1) * 3 + 0];
                sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
            }
            NL_CHECK(fabs(sum_right) < 1.0e-7,
                     "CPS4R 平面应力单轴侧边自由反力应为零");
            expected = lambda_y * second_piola[1] * 2.0;
            NL_CHECK(fabs(sum_top - expected) <
                         1.0e-7 * fmax(1.0, fabs(expected)),
                     "CPS4R 平面应力单轴顶边反力应与解析解一致");
            NL_CHECK(result.max_free_residual < 1.0e-8,
                     "CPS4R 平面应力单轴自由方程残差应收敛");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    /* CAX4R 与 CAX8R 轴对称均匀拉伸解析。 */
    {
        const double lr = 1.1;
        const double lz = 1.05;
        const double volume0 = 3.0 * pi;
        int group;

        for (group = 0; group < 2; ++group) {
            const char *element_type = (group == 0) ? "CAX4R" : "CAX8R";
            const int expected_per_element = (group == 0) ? 1 : 4;
            char base[16384];
            char hyper_material[256];
            double radial_sum = 0.0;
            double axial_sum = 0.0;
            long node_index;
            int point_count;

            NL_REQUIRE(build_2d_axisym_patch_input(
                           base, sizeof(base), element_type, lr, lz),
                       "构造轴对称减缩超弹性均匀拉伸输入失败");
            snprintf(hyper_material, sizeof(hyper_material),
                     "*MATERIAL,NAME=M\n%s",
                     nl_hyperelastic_material_texts[0]);
            NL_REQUIRE(replace_substring_copy(
                           input, sizeof(input), base,
                           "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                           hyper_material),
                       "替换轴对称减缩超弹性材料失败");
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_axisym_%s.inp", element_type);
            status = run_nl_case(name, input, &model, &spec, &result,
                                 &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(result.element_ip_count[0] == expected_per_element,
                     "对称轴减缩超弹性积分点数量应与减缩规则一致");
            memset(deformation, 0, sizeof(deformation));
            deformation[0][0] = lr;
            deformation[1][1] = lz;
            deformation[2][2] = lr;
            nl_test_neohooke_reference(
                c10, d1, (const double (*)[3])deformation, second_piola,
                cauchy);
            point_count =
                (int)result.element_ip_offset[model.element_count];
            for (i = 0; i < point_count; ++i) {
                NL_CHECK(fabs(result.element_strain[i * 6 + 0] -
                              0.5 * (lr * lr - 1.0)) < 1.0e-9 &&
                             fabs(result.element_strain[i * 6 + 1] -
                                  0.5 * (lz * lz - 1.0)) < 1.0e-9 &&
                             fabs(result.element_strain[i * 6 + 2] -
                                  0.5 * (lr * lr - 1.0)) < 1.0e-9,
                         "轴对称减缩超弹性积分点应变应为均匀解析值");
                scale = 1.0;
                {
                    int component;

                    for (component = 0; component < 6; ++component) {
                        scale = fmax(scale, fabs(cauchy[component]));
                    }
                    for (component = 0; component < 6; ++component) {
                        NL_CHECK(
                            fabs(result.element_stress[i * 6 + component] -
                                 cauchy[component]) <=
                                1.0e-7 * scale,
                            "轴对称减缩超弹性 Cauchy 应力应与解析解一致");
                    }
                }
            }
            for (node_index = 0; node_index < model.node_count;
                 ++node_index) {
                radial_sum +=
                    result.reactions[node_index * 3 + 0] *
                    model.nodes[node_index].xyz[0];
                axial_sum +=
                    result.reactions[node_index * 3 + 1] *
                    model.nodes[node_index].xyz[1];
            }
            expected =
                lr * (second_piola[0] + second_piola[2]) * volume0;
            NL_CHECK(fabs(radial_sum - expected) <
                         1.0e-7 * fmax(1.0, fabs(expected)),
                     "轴对称减缩超弹性径向反力应满足虚功恒等式");
            expected = lz * second_piola[1] * volume0;
            NL_CHECK(fabs(axial_sum - expected) <
                         1.0e-7 * fmax(1.0, fabs(expected)),
                     "轴对称减缩超弹性轴向反力应满足虚功恒等式");
            NL_CHECK(result.max_free_residual < 1.0e-7,
                     "轴对称减缩超弹性均匀拉伸残差应收敛");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试二维减缩超弹性载荷与增量控制：CPS4R/CPE4R 死压力振幅与
 * *STEP,INC=2、*STATIC,DIRECT 联合、INC 上限拒绝、重力与离心参考体力
 * 反力平衡，以及 CPS4R 大压缩自动增量回退与线搜索收敛。
 */
static void test_2d_reduced_hyperelastic_loads_increments(void)
{
    char cps4r_mesh[4096];
    char cpe4r_mesh[4096];
    char hyper_input[8192];
    char limited_input[8192];
    char gravity_input[8192];
    char centrifugal_input[8192];
    char compression_input[8192];
    const char *block_meshes[2];
    const char *hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    int mesh_index;
    int status;

    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");
    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    block_meshes[0] = cps4r_mesh;
    block_meshes[1] = cpe4r_mesh;

    for (mesh_index = 0; mesh_index < 2; ++mesh_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        double sum_x;
        double sum_y;
        int node;

        NL_REQUIRE(build_2d_nl_case_text(
                       hyper_input, sizeof(hyper_input),
                       block_meshes[mesh_index], NULL, NULL,
                       hyper_material,
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n",
                       "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n",
                       ",NLGEOM,INC=2",
                       "*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n", "",
                       "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n",
                       print_text),
                   "构造减缩超弹性压力振幅输入失败");
        status = run_nl_case("nl_2d_red_hyper_pressure.inp", hyper_input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 &&
                     result.increment_count == 2 &&
                     result.history_count == 2 &&
                     fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                     fabs(result.history_times[1] - 1.0) < 1.0e-12,
                 "减缩超弹性 *STEP,INC=2 与 *STATIC,DIRECT 应完成两个固定增量");
        NL_CHECK(result.element_ip_count[0] == 1,
                 "减缩超弹性块体应保持单点积分输出");
        sum_y = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_y - 20.0) < 1.0e-5,
                 "减缩超弹性死压力顶边合力应与参考构型 2*p*t 平衡");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(replace_substring_copy(
                       limited_input, sizeof(limited_input), hyper_input,
                       "*STEP,NLGEOM,INC=2", "*STEP,NLGEOM,INC=1"),
                   "构造减缩超弹性 INC 上限输入失败");
        status = run_nl_case("nl_2d_red_hyper_inc_limit.inp",
                             limited_input, &model, &spec, &result,
                             &error);
        NL_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
                 "减缩超弹性应遵守 *STEP,INC 增量上限并明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_2d_nl_case_text(
                       gravity_input, sizeof(gravity_input),
                       block_meshes[mesh_index], NULL, NULL,
                       "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                       "50.,0.001\n*DENSITY\n2.\n",
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n", "",
                       "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩超弹性重力输入失败");
        status = run_nl_case("nl_2d_red_hyper_gravity.inp", gravity_input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        sum_y = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
                 "减缩超弹性重力总反力应等于参考体积 rho*g*V");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_2d_nl_case_text(
                       centrifugal_input, sizeof(centrifugal_input),
                       block_meshes[mesh_index], NULL, NULL,
                       "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                       "50.,0.001\n*DENSITY\n2.\n",
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n", "",
                       "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩超弹性离心输入失败");
        status = run_nl_case("nl_2d_red_hyper_centrifugal.inp",
                             centrifugal_input, &model, &spec, &result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        sum_x = 0.0;
        sum_y = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            sum_x += result.reactions[node * 3 + 0];
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                     fabs(sum_y + 0.08) < 1.0e-7,
                 "减缩超弹性离心死载荷总反力应等于参考体力积分的相反数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;

        NL_REQUIRE(build_2d_nl_case_text(
                       compression_input, sizeof(compression_input),
                       cps4r_mesh, NULL, NULL, hyper_material,
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n1.,1.,1.e-6,1.\n",
                       "*BOUNDARY\nTOP,2,2,-1.2\n", "",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造 CPS4R 超弹性大压缩输入失败");
        status = run_nl_case("nl_2d_red_hyper_cps4r_compress.inp",
                             compression_input, &model, &spec, &result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.increment_count >= 2,
                 "CPS4R 超弹性大压缩未单增量收敛时应自动回退增量");
        NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) <
                     1.0e-8,
                 "CPS4R 超弹性大压缩最终顶边位移应达到规定值");
        NL_CHECK(result.max_free_residual < 1.0e-7,
                 "CPS4R 超弹性大压缩回退收敛后残差应满足容差");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维减缩超弹性结果输出：CPS4R 单点 Green-Lagrange/Cauchy（含
 * 平面应力 Ezz 与 σzz≈0）、常值外推和两个增量历史，CAX8R 2x2 四点均匀
 * 场与双线性外推，以及 .dat/.frd/.sta/.cvg 输出块。
 */
static void test_2d_reduced_hyperelastic_output(void)
{
    const double lambda_y = 1.1;
    const double lateral =
        nl_test_neohooke_lateral_stretch(50.0, 0.001, lambda_y, 0);
    char cps4r_mesh[4096];
    char input[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    double scale;
    int node;
    int status;
    int i;

    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lateral;
    deformation[1][1] = lambda_y;
    deformation[2][2] = lateral;
    nl_test_neohooke_reference(50.0, 0.001,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_REQUIRE(build_2d_nl_case_text(
                   input, sizeof(input), cps4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                   "50.,0.001\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,0.2\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
                   "*EL PRINT,ELSET=E\nS,E\n"
                   "*NODE FILE\nU,RF,ROT,NT\n*EL FILE\nS,E\n"),
               "构造 CPS4R 超弹性输出输入失败");
    status = run_nl_case("nl_2d_red_hyper_output.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count == 2 &&
                 result.history_count == 2 &&
                 result.element_ip_count[0] == 1,
             "CPS4R 超弹性输出应完成两个增量、单点积分并保存历史");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-8 &&
                 fabs(result.element_strain[2] -
                      0.5 * (lateral * lateral - 1.0)) < 1.0e-8,
             "CPS4R 平面应力超弹性积分点应变应与解析解一致");
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-6 * scale,
                 "CPS4R 平面应力超弹性积分点 Cauchy 应力应与解析解一致");
    }
    for (node = 0; node < model.node_count; ++node) {
        NL_CHECK(fabs(result.nodal_strain[node * 6 + 2] -
                      0.5 * (lateral * lateral - 1.0)) < 1.0e-6 &&
                     fabs(result.nodal_stress[node * 6 + 1] -
                          cauchy[1]) <= 1.0e-6 * scale &&
                     fabs(result.nodal_stress[node * 6 + 2]) <
                         1.0e-6 * scale,
                 "CPS4R 单点常值外推节点应变和应力应与解析值一致");
    }
    snprintf(base, sizeof(base), "%s/nl_2d_red_hyper_output",
             g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base,
                                      &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path,
                           "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path,
                               "forces (fx,fy,fz) for set NALL") &&
                 file_contains(
                     path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "CPS4R 超弹性 DAT 应包含位移、反力、转角、温度、应力和应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "CPS4R 超弹性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/"
             "TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "CPS4R 超弹性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "CPS4R 超弹性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CAX8R 2x2 四点均匀场与双线性外推。 */
    {
        const double lr = 1.1;
        const double lz = 1.05;
        const double err = 0.5 * (lr * lr - 1.0);
        const double ezz = 0.5 * (lz * lz - 1.0);
        char patch[16384];
        char hyper_material[256];
        int point_count;
        int node_index;

        NL_REQUIRE(build_2d_axisym_patch_input(
                       patch, sizeof(patch), "CAX8R", lr, lz),
                   "构造 CAX8R 超弹性输出输入失败");
        snprintf(hyper_material, sizeof(hyper_material),
                 "*MATERIAL,NAME=M\n%s",
                 nl_hyperelastic_material_texts[0]);
        NL_REQUIRE(replace_substring_copy(
                       input, sizeof(input), patch,
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                       hyper_material),
                   "替换 CAX8R 超弹性材料失败");
        status = run_nl_case("nl_2d_red_hyper_cax8r_output.inp", input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 &&
                     result.element_ip_count[0] == 4,
                 "CAX8R 超弹性应保持 2x2 四点积分结果");
        point_count =
            (int)result.element_ip_offset[model.element_count];
        for (i = 0; i < point_count; ++i) {
            NL_CHECK(fabs(result.element_strain[i * 6 + 0] - err) <
                         1.0e-9 &&
                         fabs(result.element_strain[i * 6 + 1] - ezz) <
                             1.0e-9 &&
                         fabs(result.element_strain[i * 6 + 2] - err) <
                             1.0e-9,
                     "CAX8R 四点积分超弹性应变应为均匀解析值");
        }
        for (node_index = 0; node_index < model.node_count; ++node_index) {
            NL_CHECK(fabs(result.nodal_strain[node_index * 6] - err) <
                         1.0e-8 &&
                         fabs(result.nodal_strain[node_index * 6 + 1] -
                              ezz) < 1.0e-8 &&
                         fabs(result.nodal_strain[node_index * 6 + 2] -
                              err) < 1.0e-8,
                     "CAX8R 四点双线性外推在均匀超弹性场下应还原节点应变");
        }
        snprintf(base, sizeof(base), "%s/nl_2d_red_hyper_cax8r_output",
                 g_nl_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(path, sizeof(path), "%s.dat", base);
        NL_CHECK(file_contains(path, "stresses (elem, integ.pnt.") &&
                     file_contains(path, "strains (elem, integ.pnt."),
                 "CAX8R 超弹性 DAT 应写出积分点应力应变块");
        snprintf(path, sizeof(path), "%s.frd", base);
        NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                     file_contains(path, " -4  STRESS      6    1") &&
                     file_contains(path, " -4  TOSTRAIN    6    1"),
                 "CAX8R 超弹性 FRD 应写出位移和应力应变块");
        snprintf(path, sizeof(path), "%s.sta", base);
        NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
                 "CAX8R 超弹性应写出 .sta 增量摘要");
        snprintf(path, sizeof(path), "%s.cvg", base);
        NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
                 "CAX8R 超弹性应写出 .cvg 收敛摘要");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维减缩超弹性错误边界：与塑性/蠕变材料共存、温度场、接触/绑定
 * 组合、无效超弹性参数（D_i=0、温度相关数据、N>3）和未启用 NLGEOM
 * 均明确报错；同时确认二维减缩单元 + 线弹性与 StVK 路径回归不受影响。
 */
static void test_2d_reduced_hyperelastic_rejections(void)
{
    static const char *const extra_materials[2] = {
        "*ELASTIC\n1000.,0.3\n*PLASTIC\n10.,0.\n20.,0.1\n",
        "*ELASTIC\n1000.,0.3\n*CREEP,LAW=NORTON\n1.e-5,1.,0.\n"
    };
    static const char *const invalid_materials[4] = {
        "*HYPERELASTIC,NEO HOOKE\n50.,0.\n",
        "*HYPERELASTIC,NEO HOOKE\n50.,0.001,300.\n",
        "*HYPERELASTIC,OGDEN,N=4\n"
        "1.,2.,1.,2.,1.,2.,0.001,0.002,0.003\n",
        "*HYPERELASTIC,POLYNOMIAL,N=2\n"
        "30.,20.,1.,1.,1.,0.001,0.002,300.\n"
    };
    static const char *const invalid_tokens[4] = {
        "D1", "温度", "N 必须", "温度"
    };
    static const char *const tie_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const contact_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const no_nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPE4R,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    char hyper_material[256];
    char name[160];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int type_index;
    int material_index;
    int status;

    snprintf(hyper_material, sizeof(hyper_material),
             "*MATERIAL,NAME=M\n%s", nl_hyperelastic_material_texts[0]);
    for (type_index = 0; type_index < 4; ++type_index) {
        for (material_index = 0; material_index < 2; ++material_index) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                     "50.,0.001\n"
                     "*MATERIAL,NAME=P\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n1,2,2\n"
                     "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                     nl_2d_reduced_meshes[type_index],
                     extra_materials[material_index],
                     nl_2d_reduced_sections[type_index]);
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_reject_%s_mat%d.inp",
                     nl_2d_reduced_type_names[type_index],
                     material_index);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, "塑性或蠕变") != NULL,
                     "二维减缩超弹性与塑性或蠕变材料组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        snprintf(text, sizeof(text),
                 "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                 "50.,0.001\n*EXPANSION\n1.e-5\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP,NLGEOM\n*STATIC\n"
                 "*TEMPERATURE\nNALL,100.\n*END STEP\n",
                 nl_2d_reduced_meshes[type_index],
                 nl_2d_reduced_sections[type_index],
                 nl_2d_reduced_boundaries[type_index]);
        snprintf(name, sizeof(name), "nl_2d_red_hyper_reject_%s_temp.inp",
                 nl_2d_reduced_type_names[type_index]);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "温度载荷") != NULL,
                 "二维减缩超弹性与温度载荷组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        for (material_index = 0; material_index < 4; ++material_index) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n%s"
                     "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                     nl_2d_reduced_meshes[type_index],
                     invalid_materials[material_index],
                     nl_2d_reduced_sections[type_index],
                     nl_2d_reduced_boundaries[type_index]);
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_reject_%s_bad%d.inp",
                     nl_2d_reduced_type_names[type_index],
                     material_index);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message,
                                invalid_tokens[material_index]) != NULL,
                     "二维减缩超弹性应按既有规则拒绝无效参数/温度/N>3");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    status = run_nl_case("nl_2d_red_hyper_reject_no_nlgeom.inp",
                         no_nlgeom_input, &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
             "二维减缩超弹性未启用 *STEP,NLGEOM 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        const char *templates[2] = {tie_input, contact_input};
        int template_index;

        for (template_index = 0; template_index < 2; ++template_index) {
            for (type_index = 0; type_index < 4; ++type_index) {
                char replaced_type[8192];

                if (type_index == 3) {
                    char with_midnodes[8192];

                    NL_REQUIRE(replace_substring_copy(
                                   with_midnodes, sizeof(with_midnodes),
                                   templates[template_index],
                                   "12,5,1,0\n",
                                   "12,5,1,0\n13,5.5,0,0\n14,6,0,0\n"
                                   "15,6,0,0\n16,5,0,0\n"),
                               "添加 CAX8R 边中节点失败");
                    NL_REQUIRE(replace_substring_copy(
                                   replaced_type, sizeof(replaced_type),
                                   with_midnodes,
                                   "*ELEMENT,TYPE=CPE4,ELSET=E2\n"
                                   "2,9,10,11,12\n",
                                   "*ELEMENT,TYPE=CAX8R,ELSET=E2\n"
                                   "2,9,10,11,12,13,14,15,16\n"),
                               "替换 CAX8R 接触拒绝单元失败");
                } else {
                    NL_REQUIRE(replace_substring_copy(
                                   replaced_type, sizeof(replaced_type),
                                   templates[template_index], "CPE4",
                                   nl_2d_reduced_type_names[type_index]),
                               "替换二维减缩接触拒绝单元类型失败");
                }
                NL_REQUIRE(replace_substring_copy(
                               text, sizeof(text), replaced_type,
                               "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                               hyper_material),
                           "替换二维减缩接触拒绝超弹性材料失败");
                snprintf(name, sizeof(name),
                         "nl_2d_red_hyper_reject_contact_%d_%s.inp",
                         template_index,
                         nl_2d_reduced_type_names[type_index]);
                status = run_nl_case(name, text, &model, &spec, &result,
                                     &error);
                NL_CHECK(status != CCX_OK &&
                             strstr(error.message, "接触或绑定") != NULL,
                         "二维减缩超弹性与接触/绑定组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}

/*
 * 测试轴对称减缩单元 CAX4R/CAX8R 超弹性厚壁圆筒大变形内压：与同网格
 * 完全积分 CAX4/CAX8 对比内壁径向位移，核对积分点数量（CAX4R 单点、
 * CAX8R 2x2 四点）、轴向反力平衡与自由方程残差收敛。
 */
static void test_2d_reduced_hyperelastic_cylinder(void)
{
    const int radial_count = 4;
    const double pressure = 50.0;
    char base[16384];
    char text[16384];
    char hyper_material[256];
    double inner_displacement[4];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int group;
    int status;

    snprintf(hyper_material, sizeof(hyper_material),
             "*MATERIAL,NAME=M\n%s", nl_hyperelastic_material_texts[0]);
    for (group = 0; group < 4; ++group) {
        int expected_points;

        if (group == 0) {
            expected_points = 1;
        } else if (group == 1) {
            expected_points = 4;
        } else if (group == 2) {
            expected_points = 4;
        } else {
            expected_points = 9;
        }

        if (group < 2) {
            NL_REQUIRE(build_2d_axisym_cylinder_input(
                           base, sizeof(base), radial_count, pressure),
                       "构造轴对称超弹性厚壁圆筒输入失败");
            NL_REQUIRE(replace_substring_copy(
                           text, sizeof(text), base,
                           "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                           hyper_material),
                       "替换轴对称超弹性厚壁圆筒材料失败");
            if (group == 0) {
                NL_REQUIRE(replace_substring_copy(
                               base, sizeof(base), text, "TYPE=CAX4,",
                               "TYPE=CAX4R,"),
                           "替换 CAX4R 圆筒单元类型失败");
                snprintf(text, sizeof(text), "%s", base);
            }
        } else {
            NL_REQUIRE(build_2d_axisym_cylinder_cax8_input(
                           base, sizeof(base), radial_count, pressure),
                       "构造轴对称超弹性 CAX8R 圆筒输入失败");
            NL_REQUIRE(replace_substring_copy(
                           text, sizeof(text), base,
                           "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                           hyper_material),
                       "替换轴对称超弹性 CAX8R 圆筒材料失败");
            if (group == 3) {
                NL_REQUIRE(replace_substring_copy(
                               base, sizeof(base), text, "TYPE=CAX8R,",
                               "TYPE=CAX8,"),
                           "替换 CAX8 圆筒单元类型失败");
                snprintf(text, sizeof(text), "%s", base);
            }
        }
        status = run_nl_case("nl_2d_red_hyper_cylinder.inp", text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 &&
                     result.element_ip_count[0] == expected_points &&
                     result.max_free_residual < 1.0e-4,
                 "轴对称减缩超弹性厚壁圆筒应使用减缩积分并收敛");
        NL_CHECK(result.displacements[0] > 0.03 &&
                     fabs(result.reactions[1]) < 1.0e-4,
                 "轴对称减缩超弹性厚壁圆筒内压应产生正径向位移且轴向"
                 "反力为零");
        inner_displacement[group] = result.displacements[0];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    NL_CHECK(fabs(inner_displacement[0] - inner_displacement[1]) <=
                 5.0e-2 * fmax(1.0, fabs(inner_displacement[1])),
             "CAX4R 超弹性厚壁圆筒内壁位移应与 CAX4 完全积分一致");
    NL_CHECK(fabs(inner_displacement[2] - inner_displacement[3]) <=
                 5.0e-2 * fmax(1.0, fabs(inner_displacement[3])),
             "CAX8R 超弹性厚壁圆筒内壁位移应与 CAX8 完全积分一致");
}

/*
 * 构造带对称边界和右端表面压力的单单元泡沫超弹性立方体输入。
 * buffer、size：输出缓冲区和字节数；element_type：C3D8、C3D8R 或 C3D20R；
 * material_text：材料定义文本；model_extra：*STEP 前附加文本（表面、振幅等）；
 * step_keyword：*STEP 选项附加文本；static_text：*STATIC 及其数据行；
 * load_text：分析步内载荷文本；output_text：分析步内输出请求文本。
 * 返回值：成功返回 1，单元类型不支持或缓冲区不足返回 0。
 * 边界条件为 x=0、y=0、z=0 三个对称面的法向位移固定，右端面 S4 施加
 * *DSLOAD 压力；该设置允许均匀单轴拉伸/压缩的解析变形场。
 */
static int build_hyperfoam_cube_input(char *buffer, size_t size,
                                      const char *element_type,
                                      const char *material_text,
                                      const char *model_extra,
                                      const char *step_keyword,
                                      const char *static_text,
                                      const char *load_text,
                                      const char *output_text)
{
    size_t used = 0;
    int twenty = strcmp(element_type, "C3D20R") == 0;

    if (strcmp(element_type, "C3D8") != 0 &&
        strcmp(element_type, "C3D8R") != 0 && !twenty) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    if (twenty) {
        if (!append_format(
                buffer, size, &used,
                "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                "9,0.5,0,0\n10,1,0.5,0\n11,0.5,1,0\n12,0,0.5,0\n"
                "13,0.5,0,1\n14,1,0.5,1\n15,0.5,1,1\n16,0,0.5,1\n"
                "17,0,0,0.5\n18,1,0,0.5\n19,1,1,0.5\n20,0,1,0.5\n"
                "*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"
                "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20\n"
                "*NSET,NSET=X0\n1,4,5,8,12,16,17,20\n"
                "*NSET,NSET=Y0\n1,2,5,6,9,13,17,18\n"
                "*NSET,NSET=Z0\n1,2,3,4,9,10,11,12\n")) {
            return 0;
        }
    } else if (!append_format(
                   buffer, size, &used,
                   "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                   "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                   "*ELEMENT,TYPE=%s,ELSET=EALL\n"
                   "1,1,2,3,4,5,6,7,8\n"
                   "*NSET,NSET=X0\n1,4,5,8\n"
                   "*NSET,NSET=Y0\n1,2,5,6\n"
                   "*NSET,NSET=Z0\n1,2,3,4\n",
                   element_type)) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "%s"
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                       "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
                       "%s"
                       "*STEP%s\n%s%s%s*END STEP\n",
                       material_text, model_extra, step_keyword, static_text,
                       load_text, output_text)) {
        return 0;
    }
    return 1;
}

/*
 * 测试 *HYPERFOAM 在三维实体上的大变形、载荷类型、增量控制和结果输出。
 * 覆盖 C3D8/C3D8R/C3D20R 单轴拉伸与压缩、*DSLOAD 压力、重力和离心体力、
 * 振幅缩放、*STATIC,DIRECT 固定增量、*STEP,INC 增量历史、线搜索/回退收敛
 * 以及 .dat/.frd/.sta/.cvg 结果块。
 */
static void test_hyperfoam_solid_overall(void)
{
    static const char *const foam_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
        "0.5,2.0,0.2,1.5,0.2,0.1\n";
    static const char *const foam_density_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
        "0.5,2.0,0.2,1.5,0.2,0.1\n*DENSITY\n2.\n";
    static const char *const surface_text =
        "*SURFACE,NAME=RIGHT\n1,S4\n";
    static const char *const output_text =
        "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*NODE FILE\nU,RF,ROT,NT\n"
        "*EL FILE\nS,E\n";
    static const char *const types[3] = {"C3D8", "C3D8R", "C3D20R"};
    char input[16384];
    char base[1024];
    char path[1100];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int type_index;
    int status;
    int i;

    for (type_index = 0; type_index < 3; ++type_index) {
        double reaction_sum;
        double ux;
        double uy;
        int ip_count;
        double max_axial;
        double max_lateral;

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), types[type_index], foam_material,
                       surface_text, ",NLGEOM",
                       "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DSLOAD\nRIGHT,P,-0.3\n", output_text),
                   "构造泡沫超弹性拉伸输入失败");
        snprintf(name, sizeof(name), "nl_hyperfoam_tension_%s.inp",
                 types[type_index]);
        status = run_nl_case(name, input, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0 &&
                     result.increment_count >= 2 &&
                     result.max_free_residual < 1.0e-5,
                 "泡沫超弹性拉伸应增量收敛到满载荷");
        reaction_sum = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            reaction_sum += result.reactions[i * 3 + 0];
        }
        NL_CHECK(fabs(reaction_sum + 0.3) < 1.0e-5,
                 "泡沫超弹性拉伸 x 向反力总和应平衡右端拉力");
        ux = result.displacements[6 * 3 + 0];
        uy = result.displacements[6 * 3 + 1];
        NL_CHECK(ux > 0.005 && uy < -0.001,
                 "泡沫超弹性拉伸应出现轴向伸长和横向收缩");
        ip_count = (int)result.element_ip_offset[model.element_count];
        max_axial = 0.0;
        max_lateral = 0.0;
        for (i = 0; i < ip_count; ++i) {
            max_axial = fmax(max_axial,
                             fabs(result.element_stress[i * 6 + 0]));
            max_lateral = fmax(
                max_lateral,
                fmax(fabs(result.element_stress[i * 6 + 1]),
                     fabs(result.element_stress[i * 6 + 2])));
            NL_CHECK(result.element_stress[i * 6 + 0] > 0.0,
                     "泡沫超弹性拉伸轴向 Cauchy 应力应为正");
        }
        NL_CHECK(max_axial > 0.0 &&
                     max_lateral <= 1.0e-4 * max_axial + 1.0e-8,
                 "泡沫超弹性单轴拉伸横向应力应近似为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), types[type_index], foam_material,
                       surface_text, ",NLGEOM",
                       "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DSLOAD\nRIGHT,P,0.3\n", output_text),
                   "构造泡沫超弹性压缩输入失败");
        snprintf(name, sizeof(name), "nl_hyperfoam_compression_%s.inp",
                 types[type_index]);
        status = run_nl_case(name, input, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0 &&
                     result.increment_count >= 2 &&
                     result.max_free_residual < 1.0e-5,
                 "泡沫超弹性压缩应增量收敛到满载荷");
        reaction_sum = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            reaction_sum += result.reactions[i * 3 + 0];
        }
        NL_CHECK(fabs(reaction_sum - 0.3) < 1.0e-5,
                 "泡沫超弹性压缩 x 向反力总和应平衡右端压力");
        ux = result.displacements[6 * 3 + 0];
        uy = result.displacements[6 * 3 + 1];
        NL_CHECK(ux < -0.005 && uy > 0.001,
                 "泡沫超弹性压缩应出现轴向收缩和横向膨胀");
        ip_count = (int)result.element_ip_offset[model.element_count];
        for (i = 0; i < ip_count; ++i) {
            NL_CHECK(result.element_stress[i * 6 + 0] < 0.0,
                     "泡沫超弹性压缩轴向 Cauchy 应力应为负");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    NL_REQUIRE(build_hyperfoam_cube_input(
                   input, sizeof(input), "C3D8", foam_material, surface_text,
                   ",NLGEOM,INC=3",
                   "*STATIC,DIRECT\n0.5,1.,1e-6,0.5\n",
                   "*DSLOAD\nRIGHT,P,-0.15\n", output_text),
               "构造泡沫超弹性固定增量输出输入失败");
    status = run_nl_case("nl_hyperfoam_output.inp", input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[1] - 1.0) < 1.0e-12,
             "泡沫超弹性 *STATIC,DIRECT 与 INC 应恰好完成两个增量");
    for (i = 0; i < (int)result.element_ip_offset[model.element_count]; ++i) {
        NL_CHECK(fabs(result.element_equivalent_plastic_strain[i]) < 1.0e-14,
                 "泡沫超弹性积分点等效塑性应变应保持零");
    }
    snprintf(base, sizeof(base), "%s/nl_hyperfoam_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path,
                           "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path,
                               "forces (fx,fy,fz) for set NALL") &&
                 file_contains(
                     path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "泡沫超弹性 DAT 应包含位移、反力、转角、温度、应力和应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "泡沫超弹性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "泡沫超弹性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "泡沫超弹性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        double baseline_ux;
        double amplitude_ux;
        double reaction_sum;
        char amplitude_extra[512];

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), "C3D8", foam_material,
                       surface_text, ",NLGEOM",
                       "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DSLOAD\nRIGHT,P,-0.15\n", output_text),
                   "构造泡沫超弹性恒幅值基准输入失败");
        status = run_nl_case("nl_hyperfoam_amp_base.inp", input, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        baseline_ux = result.displacements[6 * 3 + 0];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(amplitude_extra, sizeof(amplitude_extra),
                 "*SURFACE,NAME=RIGHT\n1,S4\n"
                 "*AMPLITUDE,NAME=A1\n0.,0.,1.,0.5\n");
        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), "C3D8", foam_material,
                       amplitude_extra, ",NLGEOM",
                       "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DSLOAD,AMPLITUDE=A1\nRIGHT,P,-0.3\n", output_text),
                   "构造泡沫超弹性振幅输入失败");
        status = run_nl_case("nl_hyperfoam_amp.inp", input, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        amplitude_ux = result.displacements[6 * 3 + 0];
        NL_CHECK(fabs(amplitude_ux - baseline_ux) <=
                     1.0e-4 * fmax(1.0e-12, fabs(baseline_ux)),
                 "泡沫超弹性振幅末值 0.5 应与半载荷基准结果一致");
        NL_CHECK(result.increment_count >= 1 && result.history_count >= 1 &&
                     result.final_load_factor == 1.0,
                 "泡沫超弹性振幅算例应完成增量并达到步末时间");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), "C3D8", foam_density_material,
                       "", ",NLGEOM", "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DLOAD\nEALL,GRAV,9.81,0.,-1.,0.\n", output_text),
                   "构造泡沫超弹性重力输入失败");
        status = run_nl_case("nl_hyperfoam_gravity.inp", input, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        reaction_sum = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            reaction_sum += result.reactions[i * 3 + 1];
        }
        NL_CHECK(fabs(reaction_sum - 19.62) < 1.0e-4,
                 "泡沫超弹性重力总反力应等于参考体积 rho*g*V");
        NL_CHECK(result.displacements[6 * 3 + 1] < 0.0,
                 "泡沫超弹性重力作用应产生向下位移");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), "C3D8", foam_density_material,
                       "", ",NLGEOM", "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DLOAD\nEALL,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n",
                       output_text),
                   "构造泡沫超弹性离心输入失败");
        status = run_nl_case("nl_hyperfoam_centrifugal.inp", input, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        {
            double rx = 0.0;
            double ry = 0.0;

            for (i = 0; i < model.node_count; ++i) {
                rx += result.reactions[i * 3 + 0];
                ry += result.reactions[i * 3 + 1];
            }
            NL_CHECK(fabs(rx + 0.01) < 1.0e-5 &&
                         fabs(ry + 0.01) < 1.0e-5,
                     "泡沫超弹性离心总反力应平衡 rho*omega^2*∫x dV");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    NL_REQUIRE(build_hyperfoam_cube_input(
                   input, sizeof(input), "C3D8", foam_material, surface_text,
                   ",NLGEOM,INC=100",
                   "*STATIC\n0.5,1.,1e-6,0.5\n",
                   "*DSLOAD\nRIGHT,P,0.8\n", output_text),
               "构造泡沫超弹性大压缩输入失败");
    status = run_nl_case("nl_hyperfoam_large_compression.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0 &&
                 result.increment_count >= 2 &&
                 result.max_free_residual < 1.0e-5,
             "泡沫超弹性大压缩应经增量/回退收敛到满载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_hyperfoam_cube_input(
                   input, sizeof(input), "C3D8", foam_material, surface_text,
                   "", "*STATIC\n1.,1.\n",
                   "*DSLOAD\nRIGHT,P,-0.1\n", output_text),
               "构造泡沫超弹性未启用 NLGEOM 输入失败");
    status = run_nl_case("nl_hyperfoam_no_nlgeom.inp", input, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
             "泡沫超弹性未启用 NLGEOM 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const truss_input =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
            "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
            "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
            "0.5,2.0,0.2,1.5,0.2,0.1\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
            "*BOUNDARY\n1,1,3\n2,2,3\n"
            "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";

        status = run_nl_case("nl_hyperfoam_truss.inp", truss_input, &model,
                             &spec, &result, &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "三维实体") != NULL,
                 "泡沫超弹性用于非实体单元应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}


/*
 * 比较两个非线性静力结果在全部节点上的位移、转角和积分点应力最大绝对差。
 * a、b：结果；node_count：节点数量；element_count：单元数量。
 * 返回值：最大绝对差。
 */
static double nl_kinematic_result_difference(const CcxStaticResult *a,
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

/*
 * 计算非线性静力结果全部节点位移和转角的最大绝对值。
 * result：结果；node_count：节点数量。返回值：最大绝对值。
 */
static double nl_kinematic_result_scale(const CcxStaticResult *result,
                                        ccx_int node_count)
{
    double scale = 0.0;
    ccx_int i;

    for (i = 0; i < node_count * 3; ++i) {
        if (fabs(result->displacements[i]) > scale) {
            scale = fabs(result->displacements[i]);
        }
        if (fabs(result->rotations[i]) > scale) {
            scale = fabs(result->rotations[i]);
        }
    }
    return scale;
}

/*
 * 检查 *KINEMATIC 转动/组合耦合在几何非线性齐次 MPC 路径中的小载荷
 * 线性一致性、参考节点转动自由度激活和方程关系。
 */
static void test_kinematic_rotational_nonlinear(void)
{
    static const char *const combined_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n1,6\n";
    static const char *const rotation_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult linear;
    CcxError error;
    char text[4096];
    double difference;
    double scale;
    ccx_int node2;
    ccx_int ref_node;
    int axis;
    int status;

    /* 组合 1～6 耦合小载荷几何非线性应与线性静力和方程关系一致。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,3,1.e-6\n*END STEP\n",
             combined_prefix);
    status = run_nl_case("nl_kin_combined_linear.inp", text, &model, &spec,
                         &linear, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(linear.is_nonlinear == 0,
             "线性静力对照结果不应标记为非线性");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,3,1.e-6\n*END STEP\n",
             combined_prefix);
    status = run_nl_case("nl_kin_combined.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear != 0,
             "几何非线性耦合结果应标记为非线性");
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 3);
    {
        double r[3] = {model.nodes[node2].xyz[0] -
                           model.nodes[ref_node].xyz[0],
                       model.nodes[node2].xyz[1] -
                           model.nodes[ref_node].xyz[1],
                       model.nodes[node2].xyz[2] -
                           model.nodes[ref_node].xyz[2]};
        double theta[3] = {result.rotations[ref_node * 3 + 0],
                           result.rotations[ref_node * 3 + 1],
                           result.rotations[ref_node * 3 + 2]};

        NL_CHECK(fabs(result.rotations[node2 * 3 + 0] - theta[0]) <
                     1.0e-10 &&
                     fabs(result.rotations[node2 * 3 + 1] - theta[1]) <
                         1.0e-10 &&
                     fabs(result.rotations[node2 * 3 + 2] - theta[2]) <
                         1.0e-10,
                 "非线性组合耦合表面节点转动应等于参考节点转动");
        for (axis = 0; axis < 3; ++axis) {
            double cross[3];
            cross[0] = theta[1] * r[2] - theta[2] * r[1];
            cross[1] = theta[2] * r[0] - theta[0] * r[2];
            cross[2] = theta[0] * r[1] - theta[1] * r[0];
            NL_CHECK(fabs(result.displacements[node2 * 3 + axis] -
                          (result.displacements[ref_node * 3 + axis] +
                           cross[axis])) < 1.0e-10,
                     "非线性组合耦合位移应满足 u_node=u_ref+theta×r");
        }
        NL_CHECK(fabs(theta[1]) > 1.0e-8 &&
                     fabs(result.max_free_residual) < 1.0e-8,
                 "非线性耦合参考节点转动应非零且残差收敛");
    }
    difference = nl_kinematic_result_difference(&result, &linear,
                                                model.node_count,
                                                model.element_count);
    scale = nl_kinematic_result_scale(&linear, model.node_count);
    NL_CHECK(difference <= 1.0e-4 * (scale > 1.0 ? scale : 1.0),
             "小载荷非线性组合耦合结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&linear);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 纯转动耦合小载荷几何非线性应与线性静力一致。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,4,1.e-6\n*END STEP\n",
             rotation_prefix);
    status = run_nl_case("nl_kin_rotation_linear.inp", text, &model, &spec,
                         &linear, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,4,1.e-6\n*END STEP\n",
             rotation_prefix);
    status = run_nl_case("nl_kin_rotation.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 3);
    NL_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                  result.rotations[ref_node * 3 + 0]) < 1.0e-10 &&
                 fabs(result.rotations[node2 * 3 + 1]) < 1.0e-10 &&
                 fabs(result.rotations[node2 * 3 + 2]) < 1.0e-10,
             "非线性纯转动耦合表面节点应只产生与参考节点相同的绕轴转角");
    NL_CHECK(fabs(result.displacements[node2 * 3 + 0]) < 1.0e-10 &&
                 fabs(result.displacements[node2 * 3 + 1]) < 1.0e-10 &&
                 fabs(result.displacements[node2 * 3 + 2]) < 1.0e-10,
             "非线性纯转动耦合不应产生平移位移");
    difference = nl_kinematic_result_difference(&result, &linear,
                                                model.node_count,
                                                model.element_count);
    scale = nl_kinematic_result_scale(&linear, model.node_count);
    NL_CHECK(difference <= 1.0e-4 * (scale > 1.0 ? scale : 1.0),
             "小载荷非线性纯转动耦合结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&linear);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}


/*
 * 运行全部阶段5几何非线性测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_nl_workdir = argv[1];
    }
    test_nlgeom_parser();
    test_truss_nlgeom();
    test_beam_nlgeom();
    test_solid_nlgeom();
    test_shell_nlgeom();
    test_shell_offset_nonlinear_rejection();
    test_beam_offset_nonlinear_rejection();
    test_spring_nlgeom();
    test_nlgeom_errors();
    test_nlgeom_prescribed();
    test_nlgeom_temperature_and_direct();
    test_nlgeom_temperature_dependent();
    test_nlgeom_nonsolid_temperature_truss();
    test_nlgeom_nonsolid_temperature_beams();
    test_nlgeom_nonsolid_temperature_shells();
    test_nlgeom_nonsolid_temperature_direct();
    test_nlgeom_nonsolid_temperature_consistency();
    test_nlgeom_nonsolid_temperature_stiffness();
    test_nlgeom_nonsolid_temperature_errors();
    test_nlgeom_mpc();
    test_nlgeom_centrifugal();
    test_nlgeom_dsload_pressure();
    test_nlgeom_temperature_output();
    test_nlgeom_rotation_output();
    test_2d_nlgeom_element_types();
    test_2d_nlgeom_plane_stress_types();
    test_2d_nlgeom_rejections();
    test_2d_nlgeom_plane_strain_analytical();
    test_2d_nlgeom_plane_stress_analytical();
    test_2d_nlgeom_axisymmetric_analytical();
    test_2d_nlgeom_objectivity();
    test_2d_nlgeom_tangent_energy();
    test_2d_nlgeom_geometry_errors();
    test_2d_nlgeom_loads_and_increments();
    test_2d_nlgeom_plane_stress_loads_and_increments();
    test_2d_nlgeom_results_output();
    test_2d_nlgeom_plane_stress_results_output();
    test_2d_nlgeom_thick_cylinder_and_cutback();
    test_2d_nlgeom_mpc();
    test_2d_reduced_nlgeom_types();
    test_2d_reduced_nlgeom_hourglass();
    test_2d_reduced_nlgeom_analytical();
    test_2d_reduced_nlgeom_loads_increments();
    test_2d_reduced_nlgeom_cylinder();
    test_2d_reduced_nlgeom_results_output();
    test_2d_hyperelastic_element_types();
    test_2d_hyperelastic_models();
    test_2d_hyperelastic_3d_consistency();
    test_2d_hyperelastic_plane_strain_analytical();
    test_2d_hyperelastic_plane_stress_analytical();
    test_2d_hyperelastic_axisymmetric_analytical();
    test_2d_hyperelastic_objectivity();
    test_2d_hyperelastic_tangent_energy();
    test_2d_hyperelastic_large_deformation_types();
    test_2d_hyperelastic_loads_increments();
    test_2d_hyperelastic_output();
    test_2d_hyperelastic_rejections();
    test_2d_reduced_hyperelastic_types();
    test_2d_reduced_hyperelastic_models();
    test_2d_reduced_hyperelastic_uniform_consistency();
    test_2d_reduced_hyperelastic_hourglass();
    test_2d_reduced_hyperelastic_analytical();
    test_2d_reduced_hyperelastic_cylinder();
    test_2d_reduced_hyperelastic_loads_increments();
    test_2d_reduced_hyperelastic_output();
    test_2d_reduced_hyperelastic_rejections();
    test_hyperfoam_solid_overall();
    test_kinematic_rotational_nonlinear();
    if (g_nl_failures == 0) {
        printf("几何非线性测试通过：%d 项检查\n", g_nl_checks);
    } else {
        printf("几何非线性测试失败：%d/%d 项检查未通过\n",
               g_nl_failures, g_nl_checks);
    }
    return g_nl_failures == 0 ? 0 : 1;
}
