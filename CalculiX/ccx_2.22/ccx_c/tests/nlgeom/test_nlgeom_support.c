#include "test_nlgeom_common.h"

/* 当前测试累计检查数和失败数。 */
int g_nl_checks = 0;

int g_nl_failures = 0;

const char *g_nl_workdir = ".";

/*
 * 向文本缓冲区追加格式化内容。
 * buffer：目标缓冲区；size：缓冲区大小；used：已用长度地址；format：格式串；
 * 后续参数：格式参数。返回值：成功返回 1，空间不足或格式错误返回 0。
 */
int append_format(char *buffer, size_t size, size_t *used,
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
int file_contains(const char *path, const char *needle)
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
double array_max_abs_difference(const double *left,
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
double array_max_abs_value(const double *values, size_t count)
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
int replace_substring_copy(char *dest, size_t size, const char *source,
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
const char *const nl_2d_type_names[8] = {
    "CPE3", "CPE4", "CPE6", "CPE8", "CAX3", "CAX4", "CAX6", "CAX8"
};

/* 二维几何非线性八种完全积分单元的单单元网格文本。 */
const char *const nl_2d_meshes[8] = {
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
const char *const nl_2d_boundaries[8] = {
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
const char *const nl_2d_sections[8] = {
    "1.\n", "1.\n", "1.\n", "1.\n", "", "", "", ""
};

/* 二维几何非线性单单元测试的小集中载荷。 */
const char *const nl_2d_loads[8] = {
    "3,2,1.0e-3\n", "3,2,1.0e-3\n", "3,2,1.0e-3\n", "3,2,1.0e-3\n",
    "2,1,1.0e-3\n", "3,1,1.0e-3\n", "5,1,1.0e-3\n", "3,1,1.0e-3\n"
};

/* 平面应力四种完全积分单元的类型名。 */
const char *const nl_2d_cps_type_names[4] = {
    "CPS3", "CPS4", "CPS6", "CPS8"
};

/* 平面应力四种完全积分单元的单单元网格文本。 */
const char *const nl_2d_cps_meshes[4] = {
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
const char *const nl_2d_reduced_type_names[4] = {
    "CPS4R", "CPE4R", "CAX4R", "CAX8R"
};

/* 二维几何非线性四种减缩积分单元的单单元网格文本。 */
const char *const nl_2d_reduced_meshes[4] = {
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
const char *const nl_2d_reduced_boundaries[4] = {
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n",
    "1,1,2\n2,2,2\n4,1,1\n"
};

/* 二维几何非线性四种减缩积分单元的单单元截面厚度行（轴对称为空）。 */
const char *const nl_2d_reduced_sections[4] = {
    "1.\n", "1.\n", "", ""
};

/* 二维几何非线性四种减缩积分单元的小集中载荷。 */
const char *const nl_2d_reduced_loads[4] = {
    "3,2,1.0e-3\n", "3,2,1.0e-3\n", "3,1,1.0e-3\n", "3,1,1.0e-3\n"
};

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
void nl_test_neohooke_reference(const double c10, const double d1,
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
double nl_test_neohooke_lateral_stretch(double c10, double d1,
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
int nl_test_parse_hyper_element(const char *name, const char *mesh,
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
const char *const nl_hyperelastic_material_texts[14] = {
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
int nl_test_hyperelastic_moduli(const CcxMaterial *material,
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
int parse_nl_case(const char *name, const char *text, CcxModel *model,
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
int run_nl_case(const char *name, const char *text, CcxModel *model,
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
int build_2d_nl_case_text(char *buffer, size_t size,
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
void check_2d_reduced_zero_tangent(const char *name, const char *mesh,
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
void check_2d_reduced_hourglass_force(const char *name,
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
void check_2d_reduced_tangent(const char *name, const char *mesh,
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
int build_truss_case(char *buffer, size_t size, int nlgeom, double load,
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
int build_beam_case(char *buffer, size_t size, int nlgeom, double load)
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
int build_b32_case(char *buffer, size_t size, int nlgeom, double load)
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
int build_solid_case(char *buffer, size_t size, int nlgeom, double load,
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
int build_shell_case(char *buffer, size_t size, int nlgeom, double load)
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
 * 构造均匀受热的单 C3D8 立方体输入，static_line 为 *STATIC 行，
 * 其中 direct 为 1 时使用 *STATIC,DIRECT。
 * buffer：输出文本；size：缓冲区大小；direct：是否启用 DIRECT；
 * static_line：*STATIC 数据行。返回值：成功返回 1，缓冲区不足返回 0。
 */
int build_thermal_cube(char *buffer, size_t size, int direct,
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
 * 构造非线性静力单轴拉伸立方体输入文本。
 * buffer：输出缓冲区；size：缓冲区大小；material_block：材料定义文本；
 * element_type：单元类型名。返回值：成功返回 1，空间不足返回 0。
 */
int build_nl_tension_cube(char *buffer, size_t size,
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
 * 给出壳单元温度测试所用平面网格的节点坐标。
 * type：壳类型名称；coords：输出最多 8 个节点的 x、y 坐标。
 * 返回值：成功返回节点数量，未知类型返回 0。
 */
int shell_temperature_coordinates(const char *type, double coords[8][2])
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
int build_beam_temperature_input(char *buffer, size_t size,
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
