#include "test_material_common.h"

/* 当前测试累计检查数和失败数。 */
int g_mat_checks = 0;

int g_mat_failures = 0;

const char *g_mat_workdir = ".";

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
 * 读取 FRD 文件中最后一次出现的标量节点结果块。
 * path：文件路径；block：块名；model：模型；values：输出 node_count 数组。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
int read_frd_last_scalar_block(const char *path, const char *block,
                                      const CcxModel *model, double *values)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;
    size_t i;

    if (file == NULL) {
        return 0;
    }
    memset(values, 0, (size_t)model->node_count * sizeof(*values));
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];
            if (sscanf(line + 3, "%31s", name) == 1 &&
                strcmp(name, block) == 0) {
                in_block = 1;
                found = 1;
            } else {
                in_block = 0;
            }
            continue;
        }
        if (in_block && strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            continue;
        }
        if (in_block && strncmp(line, " -1", 3) == 0) {
            long node_id = strtol(line + 3, NULL, 10);
            char field[16];
            double value;
            memcpy(field, line + 13, 12);
            field[12] = '\0';
            value = strtod(field, NULL);
            for (i = 0; i < (size_t)model->node_count; ++i) {
                if (model->nodes[i].id == (ccx_int)node_id) {
                    values[i] = value;
                    break;
                }
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 在测试工作目录写出输入文本并解析为模型和分析请求。
 * name：测试文件名；text：输入文本；model：输出模型；spec：输出分析请求；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_mat_case(const char *name, const char *text, CcxModel *model,
                          CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_mat_workdir, name);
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
 * 初始化并运行一个完整材料非线性输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int run_mat_case(const char *name, const char *text, CcxModel *model,
                        CcxAnalysisSpec *spec, CcxStaticResult *result,
                        CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_mat_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 构造带约束和集中载荷的单 C3D8 立方体输入文本。
 * buffer：输出文本；size：缓冲区大小；material_block：材料定义文本；
 * amplitude_block：振幅定义文本，可为空串；step_options：*STEP 选项；
 * static_line：*STATIC 数据行；cload_options：*CLOAD 选项；
 * total_load：总 x 向拉力，四个节点均分。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
int build_cube_case(char *buffer, size_t size,
                           const char *material_block,
                           const char *amplitude_block,
                           const char *step_options,
                           const char *static_line,
                           const char *cload_options, double total_load)
{
    size_t used = 0;
    double nodal = total_load / 4.0;

    if (!append_format(buffer, size, &used,
                       "*NODE,NSET=NALL\n"
                       "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                       "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                       "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
                       "1,1,2,3,4,5,6,7,8\n"
                       "*NSET,NSET=X0\n1,4,5,8\n")) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", material_block)) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                       "%s"
                       "*BOUNDARY\n"
                       "X0,1,1\n1,2,3\n4,3,3\n5,2,2\n",
                       amplitude_block)) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "*STEP%s\n*STATIC\n%s\n*CLOAD%s\n",
                       step_options, static_line, cload_options)) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "2,1,%.17g\n3,1,%.17g\n6,1,%.17g\n7,1,%.17g\n",
                       nodal, nodal, nodal, nodal)) {
        return 0;
    }
    return append_format(buffer, size, &used,
                         "*NODE PRINT,NSET=NALL\nU,RF\n"
                         "*NODE FILE\nU\n"
                         "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n");
}

/*
 * 把已构造的 C3D8 立方体输入中的单元类型改为 C3D8R。
 * text：输入文本；size：缓冲区大小。
 * 返回值：成功替换返回 1，找不到单元行或空间不足返回 0。
 */
int switch_cube_to_c3d8r(char *text, size_t size)
{
    const char *old_text = "*ELEMENT,TYPE=C3D8,ELSET=EALL\n";
    const char *new_text = "*ELEMENT,TYPE=C3D8R,ELSET=EALL\n";
    char *position = strstr(text, old_text);
    size_t old_length = strlen(old_text);
    size_t new_length = strlen(new_text);
    size_t tail_length;

    if (position == NULL || new_length <= old_length) {
        return 0;
    }
    tail_length = strlen(position + old_length) + 1;
    if ((size_t)(position - text) + new_length + tail_length > size) {
        return 0;
    }
    memmove(position + new_length, position + old_length, tail_length);
    memcpy(position, new_text, new_length);
    return 1;
}

/*
 * 把立方体输入中的 *STATIC 关键字替换为 *STATIC,DIRECT。
 * text：输入文本；size：缓冲区大小。
 * 返回值：成功替换返回 1，找不到关键字或空间不足返回 0。
 */
int switch_cube_static_direct(char *text, size_t size)
{
    const char *old_text = "*STATIC\n";
    const char *new_text = "*STATIC,DIRECT\n";
    char *position = strstr(text, old_text);
    size_t old_length = strlen(old_text);
    size_t new_length = strlen(new_text);
    size_t tail_length;

    if (position == NULL || new_length <= old_length) {
        return 0;
    }
    tail_length = strlen(position + old_length) + 1;
    if ((size_t)(position - text) + new_length + tail_length > size) {
        return 0;
    }
    memmove(position + new_length, position + old_length, tail_length);
    memcpy(position, new_text, new_length);
    return 1;
}

/*
 * 在立方体输入的 *NODE PRINT 之前插入一段分析步内关键字文本。
 * text：输入文本；size：缓冲区大小；block：待插入的关键字和结尾换行文本。
 * 返回值：成功插入返回 1，找不到插入点或空间不足返回 0。
 */
int insert_cube_step_block(char *text, size_t size,
                                  const char *block)
{
    const char *needle = "*NODE PRINT,NSET=NALL\n";
    char *position = strstr(text, needle);
    size_t block_length = strlen(block);
    size_t text_length = strlen(text);

    if (position == NULL || text_length + block_length >= size) {
        return 0;
    }
    memmove(position + block_length, position,
            text_length - (size_t)(position - text) + 1);
    memcpy(position, block, block_length);
    return 1;
}

/*
 * 按一维单轴应力关系构造与给定轴向总应变相容的塑性应变和应力。
 * material：J2 材料；total_axial_strain：轴向总应变；young：弹性模量；
 * plastic_strain：输出轴向等效塑性应变；stress：输出轴向应力。
 * 返回值：成功求解返回 1，区间无效返回 0。
 */
int uniaxial_plastic_state(const CcxMaterial *material,
                                  double total_axial_strain, double young,
                                  double *plastic_strain, double *stress)
{
    CcxError error;
    double lo = 0.0;
    double hi = fmax(1.0e-12, total_axial_strain);
    double mid;
    double yield;
    double slope;
    int i;

    ccx_error_init(&error);
    for (i = 0; i < 100; ++i) {
        mid = 0.5 * (lo + hi);
        if (ccx_material_yield_stress(material, mid, &yield, &slope,
                                      &error) != CCX_OK) {
            return 0;
        }
        if (yield + young * mid > young * total_axial_strain) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    *plastic_strain = 0.5 * (lo + hi);
    if (ccx_material_yield_stress(material, *plastic_strain, &yield, &slope,
                                  &error) != CCX_OK) {
        return 0;
    }
    *stress = yield;
    return 1;
}

/*
 * 填充单轴应力状态对应的总应变向量。
 * total_axial_strain：轴向总应变；plastic_strain：轴向塑性应变；
 * stress：轴向应力；young、poisson：弹性常数；strain：输出六分量总应变。
 * 横向总应变包含弹性泊松收缩和不可压缩塑性横向应变。
 */
void fill_uniaxial_strain(double total_axial_strain,
                                 double plastic_strain, double stress,
                                 double young, double poisson,
                                 double strain[6])
{
    double lateral = -poisson * stress / young - 0.5 * plastic_strain;
    memset(strain, 0, 6 * sizeof(*strain));
    strain[0] = total_axial_strain;
    strain[1] = lateral;
    strain[2] = lateral;
}

/*
 * 构造完整的二维实体非线性输入文本。
 * buffer、size：输出缓冲区及其字节数；mesh_block：节点、单元和节点集文本；
 * material_block：材料文本（可含初始条件）；section_block：截面文本；
 * boundary_block：完整 *BOUNDARY 文本（可含振幅选项）；amplitude_block：
 * 完整 *AMPLITUDE 文本或空串；step_options：追加到 *STEP 的选项（如 ",NLGEOM"）；
 * step_keyword：静力关键字（"*STATIC" 或 "*STATIC,DIRECT"）；static_line：
 * *STATIC 数据行；cload_block：完整 *CLOAD 文本或空串；step_extra_block：
 * 分析步内附加文本（如 *TEMPERATURE）或空串；print_block：节点/单元打印文本；
 * file_block：节点/单元文件输出文本或空串。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
int build_2d_case(char *buffer, size_t size,
                         const char *mesh_block,
                         const char *material_block,
                         const char *section_block,
                         const char *boundary_block,
                         const char *amplitude_block,
                         const char *step_options,
                         const char *step_keyword,
                         const char *static_line,
                         const char *cload_block,
                         const char *step_extra_block,
                         const char *print_block,
                         const char *file_block)
{
    size_t used = 0;

    if (!append_format(buffer, size, &used, "%s%s%s%s%s", mesh_block,
                       material_block, section_block, amplitude_block,
                       boundary_block)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*STEP%s\n%s\n%s\n%s%s%s%s"
                       "*END STEP\n",
                       step_options, step_keyword, static_line, cload_block,
                       step_extra_block, print_block, file_block)) {
        return 0;
    }
    return 1;
}

/*
 * 按单元类型构造一个覆盖全部二维实体类型的正例/错误输入。
 * buffer、size：输出缓冲区及字节数；element_type：二维实体类型名；material_block：
 * 材料文本；step_options：*STEP 附加选项。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 平面应变类型采用左端固定 x、底边固定 y、右端指定位移 0.01 的单轴应力条带；
 * 轴对称类型采用底边固定轴向、顶边指定轴向位移 0.01、径向自由的单轴应力状态。
 * 三角形和四边形分别使用一行两单元或一行一单元网格，节点编号统一。
 */
int build_2d_type_case(char *buffer, size_t size,
                              const char *element_type,
                              const char *material_block,
                              const char *step_options)
{
    CcxElementType type;
    const CcxElementTypeInfo *info;
    const char *nodes;
    const char *elements;
    const char *left;
    const char *bottom;
    const char *right;
    const char *bottom_axisym;
    const char *top_axisym;
    const char *section;
    char mesh[2048];
    char boundary[512];
    size_t used = 0;
    int axisymmetric;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 2) {
        return 0;
    }
    axisymmetric = ccx_element_type_is_axisymmetric(type);
    if (info->family == CCX_SHAPE_TRI3 ||
        info->family == CCX_SHAPE_QUAD4) {
        nodes = axisymmetric
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n";
        elements = (info->family == CCX_SHAPE_TRI3)
                       ? "1,1,2,3\n2,1,3,4\n"
                       : "1,1,2,3,4\n";
        left = "1,4";
        bottom = "1,2";
        right = "2,3";
        bottom_axisym = "1,2";
        top_axisym = "3,4";
    } else if (info->family == CCX_SHAPE_TRI6 ||
               info->family == CCX_SHAPE_QUAD8) {
        nodes = axisymmetric
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                      "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n9,1.5,0.5\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                      "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n9,0.5,0.5\n";
        elements = (info->family == CCX_SHAPE_TRI6)
                       ? "1,1,2,3,5,6,9\n2,1,3,4,9,7,8\n"
                       : "1,1,2,3,4,5,6,7,8\n";
        left = "1,4,8";
        bottom = "1,2,5";
        right = "2,3,6";
        bottom_axisym = "1,2,5";
        top_axisym = "3,4,7";
    } else {
        return 0;
    }
    if (axisymmetric) {
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=TOP\n%s\n",
                           nodes, element_type, elements, bottom_axisym,
                           top_axisym)) {
            return 0;
        }
        snprintf(boundary, sizeof(boundary),
                 "*BOUNDARY\nBOT,2,2\nTOP,2,2,0.01\n");
        section = axisym_quad_section_2d;
    } else {
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=LEFT\n%s\n"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=RIGHT\n%s\n",
                           nodes, element_type, elements, left, bottom,
                           right)) {
            return 0;
        }
        snprintf(boundary, sizeof(boundary),
                 "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.01\n");
        section = plane_strip_section_2d;
    }
    return build_2d_case(buffer, size, mesh, material_block, section,
                         boundary, "", step_options, "*STATIC,DIRECT",
                         "1.,1.,1.,1.", "", "", print_block_2d_default, "");
}

/*
 * 构造二维单点减缩实体带沙漏激发载荷的输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：CPS4R、CPE4R 或 CAX4R；
 * material_block：材料文本；linear：非零时构造线弹性 *STATIC 单增量输入，
 * 否则构造 *STATIC,DIRECT 多增量输入。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 平面单元采用单位正方形、左端约束 x、底边约束 y、右端指定位移 0.01 并叠加
 * 顶面反对称 y 向节点力 ±100；轴对称单元采用 r=1..2、z=0..1 单 CAX4R 单元、
 * 底边约束两个自由度、顶边指定轴向位移 0.01 并叠加顶面反对称径向节点力 ±100。
 * 该载荷在单点常应变之外激发沙漏模态，用于核对非线性路径沙漏内力/切线与
 * 线性沙漏刚度一致。
 */
int build_2d_reduced_hourglass_case(char *buffer, size_t size,
                                           const char *element_type,
                                           const char *material_block,
                                           int linear)
{
    CcxElementType type;
    char text[8192];
    size_t used = 0;
    int axisymmetric;
    int status;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    axisymmetric = ccx_element_type_is_axisymmetric(type);
    if (axisymmetric) {
        if (!append_format(
                text, sizeof(text), &used,
                "*NODE,NSET=NALL\n"
                "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n"
                "*NSET,NSET=BOT\n1,2\n*NSET,NSET=TOP\n3,4\n"
                "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                "*BOUNDARY\nBOT,2,2\nTOP,2,2,0.01\n"
                "*STEP\n%s\n%s\n"
                "*CLOAD\n3,1,100.\n4,1,-100.\n"
                "*NODE PRINT,NSET=NALL\nU,RF\n"
                "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*END STEP\n",
                element_type, material_block,
                linear ? "*STATIC" : "*STATIC,DIRECT",
                linear ? "1.,1." : "0.1,1.,0.1,0.1")) {
            return 0;
        }
    } else {
        if (!append_format(
                text, sizeof(text), &used,
                "*NODE,NSET=NALL\n"
                "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n"
                "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
                "*NSET,NSET=RIGHT\n2,3\n"
                "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
                "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.01\n"
                "*STEP\n%s\n%s\n"
                "*CLOAD\n3,2,100.\n4,2,-100.\n"
                "*NODE PRINT,NSET=NALL\nU,RF\n"
                "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*END STEP\n",
                element_type, material_block,
                linear ? "*STATIC" : "*STATIC,DIRECT",
                linear ? "1.,1." : "0.1,1.,0.1,0.1")) {
            return 0;
        }
    }
    status = snprintf(buffer, size, "%s", text);
    if (status < 0 || (size_t)status >= size) {
        return 0;
    }
    return 1;
}

/*
 * 用给定温度解析材料并对一组六分量总应变（零历史）执行材料点更新。
 * model：模型，使用第一个材料；temperature：解析温度；strain：总应变六分量；
 * result：输出材料点结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int evaluate_material_point(const CcxModel *model, double temperature,
                                   const double strain[6],
                                   CcxMaterialPointResult *result,
                                   CcxError *error)
{
    CcxMaterial resolved;
    CcxMaterialHistory history;
    int status;

    ccx_material_history_init(&history);
    status = ccx_material_resolve_temperature(&model->materials[0], temperature,
                                              &resolved, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_material_solid_update_step(&resolved, strain, &history, 0.0,
                                          0.0, result, error);
}

/*
 * 沿结果记录的非线性增量历史重放平面应变轴向总应变路径的材料点更新。
 * model：模型，使用第一个材料；result：包含 history_times 的非线性结果；
 * peak_strain：分析步结束时的轴向总应变；use_amplitude：非零时按第一个振幅
 * 曲线缩放应变，否则按分析步时间线性缩放；initial_temperature：初始温度；
 * temperature_change：分析步结束时的温度增量（按时间线性 ramp）；
 * final_result：输出最后增量结束时的材料点结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料解析或更新失败返回相应错误码。
 * 总应变只有 xx 分量非零，其余分量为零；每个增量按当前增量结束时间的总温度
 * 解析材料并扣除当前热应变后调用 J2 更新，历史在增量间依次提交。
 */
int replay_2d_axial_strain(const CcxModel *model,
                                   const CcxStaticResult *result,
                                   double peak_strain, int use_amplitude,
                                   double initial_temperature,
                                   double temperature_change,
                                   CcxMaterialPointResult *final_result,
                                   CcxError *error)
{
    CcxMaterialHistory history;
    CcxMaterialPointResult step_result;
    CcxMaterial resolved;
    double thermal[6];
    double total[6];
    double mechanical[6];
    double time;
    double factor;
    double temperature;
    double previous_time = 0.0;
    int i;
    int j;
    int status;

    ccx_material_history_init(&history);
    memset(&step_result, 0, sizeof(step_result));
    for (i = 0; i < result->history_count; ++i) {
        time = result->history_times[i];
        if (use_amplitude) {
            factor = ccx_model_amplitude_value(model, 0, time);
        } else {
            factor = time;
        }
        temperature = initial_temperature + temperature_change * time;
        memset(total, 0, sizeof(total));
        total[0] = peak_strain * factor;
        status = ccx_material_resolve_temperature(
            &model->materials[0], temperature, &resolved, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_elastic_thermal_strain_temperature(
            &model->materials[0], temperature, initial_temperature, thermal,
            error);
        if (status != CCX_OK) {
            return status;
        }
        for (j = 0; j < 6; ++j) {
            mechanical[j] = total[j] - thermal[j];
        }
        status = ccx_material_solid_update_step(
            &resolved, mechanical, &history, time - previous_time, time,
            &step_result, error);
        if (status != CCX_OK) {
            return status;
        }
        history = step_result.history;
        previous_time = time;
    }
    *final_result = step_result;
    return CCX_OK;
}

/*
 * 在给定轴向应变下求轴对称单轴应力状态的径向/环向应变。
 * material：已按当前温度解析的 J2 材料；axial_strain：轴向总应变；
 * radial_strain：输出满足 σ_rr=0 的径向（等于环向）总应变；result：输出该
 * 应变对应的材料点结果；error：错误对象。
 * 返回值：成功返回 1，材料更新失败返回 0。
 * 采用二分法在 [-0.2,0.2] 内求解径向应力为零的应变，零历史单点更新。
 */
int solve_axisym_radial_strain(const CcxMaterial *material,
                                       double axial_strain,
                                       double *radial_strain,
                                       CcxMaterialPointResult *result,
                                       CcxError *error)
{
    CcxMaterialHistory history;
    CcxMaterialPointResult point;
    double strain[6];
    double lo = -0.2;
    double hi = 0.2;
    double mid;
    int i;
    int status;

    ccx_material_history_init(&history);
    for (i = 0; i < 100; ++i) {
        mid = 0.5 * (lo + hi);
        memset(strain, 0, sizeof(strain));
        strain[0] = mid;
        strain[1] = axial_strain;
        strain[2] = mid;
        status = ccx_material_solid_update_step(material, strain, &history,
                                                0.0, 0.0, &point, error);
        if (status != CCX_OK) {
            return 0;
        }
        if (point.stress[0] > 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    *radial_strain = 0.5 * (lo + hi);
    memset(strain, 0, sizeof(strain));
    strain[0] = *radial_strain;
    strain[1] = axial_strain;
    strain[2] = *radial_strain;
    status = ccx_material_solid_update_step(material, strain, &history, 0.0,
                                            0.0, result, error);
    return status == CCX_OK;
}

/*
 * 在给定轴向应变下求平面应力单轴拉伸/压缩状态的横向应变。
 * material：已按当前温度解析的材料；old_history：增量开始时的历史变量；
 * axial_strain：轴向总应变；time_increment、analysis_time：时间增量与分析步
 * 时间；lateral_strain：输出满足 σyy=0 的横向总应变（等于面外总应变）；
 * out_of_plane_strain：输出求解得到的机械面外应变；result：输出最终材料点
 * 结果；error：错误对象。
 * 返回值：成功返回 1，材料更新失败返回 0。
 * 外层用二分法在横向应变上求解 σyy=0，内层由
 * ccx_material_plane_stress_update 求解 σzz=0。
 */
int solve_plane_stress_uniaxial(
    const CcxMaterial *material, const CcxMaterialHistory *old_history,
    double axial_strain, double time_increment, double analysis_time,
    double *lateral_strain, double *out_of_plane_strain,
    CcxMaterialPointResult *result, CcxError *error)
{
    CcxMaterialPointResult point;
    double in_plane[3];
    double lo = -1.0;
    double hi = 1.0;
    double mid;
    double zz = 0.0;
    int i;
    int status;

    for (i = 0; i < 120; ++i) {
        mid = 0.5 * (lo + hi);
        in_plane[0] = axial_strain;
        in_plane[1] = mid;
        in_plane[2] = 0.0;
        status = ccx_material_plane_stress_update(
            material, in_plane, old_history, time_increment, analysis_time,
            &zz, &point, error);
        if (status != CCX_OK) {
            return 0;
        }
        if (point.stress[1] > 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    *lateral_strain = 0.5 * (lo + hi);
    in_plane[0] = axial_strain;
    in_plane[1] = *lateral_strain;
    in_plane[2] = 0.0;
    status = ccx_material_plane_stress_update(
        material, in_plane, old_history, time_increment, analysis_time,
        out_of_plane_strain, result, error);
    return status == CCX_OK;
}

/*
 * 按非线性结果的增量历史重放平面应力固定横向应变的轴向应变和温度斜坡。
 * model：模型，使用第一个材料；result：包含 history_times 的非线性结果；
 * peak_strain：分析步结束时的轴向总应变；initial_temperature：初始温度；
 * temperature_change：分析步结束时的温度增量；final_out_of_plane_total：输出
 * 最后增量结束时的总面外应变（机械加学热）；final_result：输出最后增量的
 * 材料点结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料解析或更新失败返回相应错误码。
 * 每个增量总应变只有 xx 分量非零（yy 固定为零，zz 由平面应力条件求解），
 * 按当前总温度解析材料并扣除当前热应变后调用平面应力材料更新。
 */
int replay_plane_stress_axial_fixed_y(
    const CcxModel *model, const CcxStaticResult *result, double peak_strain,
    double initial_temperature, double temperature_change,
    double *final_out_of_plane_total, CcxMaterialPointResult *final_result,
    CcxError *error)
{
    CcxMaterialHistory history;
    CcxMaterialPointResult step_result;
    CcxMaterial resolved;
    double thermal[6];
    double in_plane[3];
    double time;
    double temperature;
    double previous_time = 0.0;
    double out_of_plane = 0.0;
    double total_zz = 0.0;
    int i;
    int status;

    ccx_material_history_init(&history);
    memset(&step_result, 0, sizeof(step_result));
    for (i = 0; i < result->history_count; ++i) {
        time = result->history_times[i];
        temperature = initial_temperature + temperature_change * time;
        status = ccx_material_resolve_temperature(
            &model->materials[0], temperature, &resolved, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_elastic_thermal_strain_temperature(
            &model->materials[0], temperature, initial_temperature, thermal,
            error);
        if (status != CCX_OK) {
            return status;
        }
        in_plane[0] = peak_strain * time - thermal[0];
        in_plane[1] = -thermal[1];
        in_plane[2] = 0.0;
        status = ccx_material_plane_stress_update(
            &resolved, in_plane, &history, time - previous_time, time,
            &out_of_plane, &step_result, error);
        if (status != CCX_OK) {
            return status;
        }
        total_zz = out_of_plane + thermal[2];
        history = step_result.history;
        previous_time = time;
    }
    *final_out_of_plane_total = total_zz;
    *final_result = step_result;
    return CCX_OK;
}

/*
 * 计算平面应力材料点应力相对背应力的 J2 等效应力。
 * stress：六分量应力；back_stress：六分量背应力（偏量形式）；返回值：相对
 * 等效应力。
 */
double plane_stress_relative_mises(const double stress[6],
                                          const double back_stress[6])
{
    double relative[6];
    double mean;
    int i;

    mean = (stress[0] + stress[1] + stress[2]) / 3.0;
    for (i = 0; i < 3; ++i) {
        relative[i] = stress[i] - mean - back_stress[i];
    }
    for (i = 3; i < 6; ++i) {
        relative[i] = stress[i] - back_stress[i];
    }
    return sqrt(1.5 * (relative[0] * relative[0] +
                       relative[1] * relative[1] +
                       relative[2] * relative[2] +
                       2.0 * (relative[3] * relative[3] +
                              relative[4] * relative[4] +
                              relative[5] * relative[5])));
}

/*
 * 解析一个预期失败的输入文本并检查错误信息包含指定关键字。
 * name：测试文件名；text：输入文本；needle：错误信息应包含的子串；
 * description：断言说明。
 */
void expect_parse_error(const char *name, const char *text,
                               const char *needle, const char *description)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case(name, text, &model, &spec, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, needle) != NULL,
              description);
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}

/*
 * 检查单立方体 J2 塑性单调加载结果的位移、反力、应力和塑性状态。
 * result：已收敛结果。
 */
void check_plastic_cube_peak(const CcxStaticResult *result)
{
    double reaction_sum = 0.0;
    double expected_ep = 0.06;
    double expected_sigma = 260.0;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int ip;
    int c;
    int i;

    MAT_CHECK(result->is_nonlinear == 1 &&
                  result->is_material_nonlinear == 1,
              "塑性立方体应标记材料非线性");
    MAT_CHECK(fabs(result->displacements[3] - 0.0613) < 1.0e-8,
              "峰值轴向位移应为 0.0613");
    MAT_CHECK(fabs(result->displacements[7] + 0.03039) < 1.0e-8 &&
                  fabs(result->displacements[14] + 0.03039) < 1.0e-8,
              "峰值横向位移应为 -0.03039");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result->reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 260.0) < 1.0e-5,
              "固定面 x 向反力总和应平衡 260 的拉力");
    MAT_CHECK(result->element_ip_count[0] == 8,
              "C3D8 应有 8 个积分点");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result->element_stress[ip * 6] - expected_sigma) <
                      1.0e-5,
                  "每个积分点轴向应力应为 260");
        MAT_CHECK(fabs(result->element_stress[ip * 6 + 1]) < 1.0e-5 &&
                      fabs(result->element_stress[ip * 6 + 2]) < 1.0e-5,
                  "单轴应力状态横向应力应为零");
        MAT_CHECK(fabs(result->element_equivalent_plastic_strain[ip] -
                       expected_ep) < 1.0e-7,
                  "每个积分点等效塑性应变应与解析值一致");
        MAT_CHECK(fabs(result->element_plastic_strain[ip * 6] - expected_ep) <
                      1.0e-7 &&
                      fabs(result->element_plastic_strain[ip * 6 + 1] +
                           0.5 * expected_ep) < 1.0e-7 &&
                      fabs(result->element_plastic_strain[ip * 6 + 2] +
                           0.5 * expected_ep) < 1.0e-7,
                  "每个积分点塑性应变张量应满足不可压缩单轴塑性");
        for (c = 3; c < 6; ++c) {
            MAT_CHECK(fabs(result->element_plastic_strain[ip * 6 + c]) <
                          1.0e-8,
                      "单轴塑性状态的剪切塑性应变应为零");
        }
    }
}

/*
 * 构造随动或混合硬化的材料记录并校验硬化曲线数据。
 * model：输出模型；combined：非零表示混合硬化（使用 200→400 随动曲线和
 * 200→300 各向同性曲线），零表示随动硬化（200→300 曲线）；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int build_hardening_material(CcxModel *model, int combined,
                                    CcxError *error)
{
    int status;

    ccx_model_init(model);
    status = ccx_model_add_material(model, "M", error);
    if (status == CCX_OK) {
        status = ccx_model_set_elastic(model, 0, 200000.0, 0.3, error);
    }
    if (status == CCX_OK) {
        status = ccx_model_set_plastic_hardening(
            model, 0,
            combined ? CCX_PLASTIC_HARDENING_COMBINED
                     : CCX_PLASTIC_HARDENING_KINEMATIC,
            error);
    }
    if (status == CCX_OK) {
        status = ccx_model_add_plastic_point(model, 0, 200.0, 0.0, error);
    }
    if (status == CCX_OK) {
        if (combined) {
            status = ccx_model_add_plastic_point(model, 0, 400.0, 0.1,
                                                error);
        } else {
            status = ccx_model_add_plastic_point(model, 0, 300.0, 0.1,
                                                error);
        }
    }
    if (status == CCX_OK && combined) {
        status = ccx_model_add_cyclic_point(model, 0, 200.0, 0.0, error);
    }
    if (status == CCX_OK && combined) {
        status = ccx_model_add_cyclic_point(model, 0, 300.0, 0.1, error);
    }
    return status;
}

/*
 * 构造同时包含三维实体和二维实体并带绑定或接触的混合模型输入。
 * buffer、size：输出缓冲区及字节数；contact_pair：0 使用 *TIE 绑定，非 0 使用
 * *CONTACT PAIR 节点面接触；element_type：二维实体类型名。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 * 该模型用于检查二维实体与接触/绑定组合在非线性入口被明确拒绝，不进入求解。
 */
int build_2d_contact_case_text(char *buffer, size_t size,
                                      int contact_pair,
                                      const char *element_type)
{
    const char *coupling =
        contact_pair
            ? "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
              "SSLAV,SMAST\n"
              "*SURFACE INTERACTION,NAME=SI1\n"
              "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
            : "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
    size_t used = 0;

    if (!append_format(
            buffer, size, &used,
            "*NODE,NSET=NALL\n"
            "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
            "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
            "*ELEMENT,TYPE=%s,ELSET=E2\n2,9,10,11,12\n"
            "*NSET,NSET=NSLAV\n5,6,7,8\n"
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n",
            element_type)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", coupling)) {
        return 0;
    }
    return append_format(
        buffer, size, &used,
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,3,3\n3,3,3\n4,1,1\n"
        "5,1,1\n6,1,1\n7,1,1\n8,1,1\n"
        "*BOUNDARY\n9,1,2\n12,1,1\n"
        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
        "*CLOAD\n10,1,100.\n11,1,100.\n*END STEP\n");
}

/*
 * 构造供平面应力材料点测试使用的 J2 塑性模型。
 * model：输出模型；hardening：0 各向同性、1 随动、2 混合；error：错误对象。
 * 返回值：成功返回 1，模型创建或参数设置失败返回 0。
 * 各向同性、随动、混合分别使用与二维条带测试相同的材料参数。
 */
int build_plane_stress_model(CcxModel *model, int hardening,
                                    CcxError *error)
{
    int status;

    ccx_model_init(model);
    status = ccx_model_add_material(model, "M", error);
    if (status == CCX_OK) {
        status = ccx_model_set_elastic(model, 0, 200000.0, 0.3, error);
    }
    if (status == CCX_OK) {
        if (hardening == 0) {
            status = ccx_model_set_plastic_hardening(
                model, 0, CCX_PLASTIC_HARDENING_ISOTROPIC, error);
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 200.0, 0.0,
                                                     error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 300.0, 0.1,
                                                     error);
            }
        } else if (hardening == 1) {
            status = ccx_model_set_plastic_hardening(
                model, 0, CCX_PLASTIC_HARDENING_KINEMATIC, error);
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 200.0, 0.0,
                                                     error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 300.0, 0.1,
                                                     error);
            }
        } else {
            status = ccx_model_set_plastic_hardening(
                model, 0, CCX_PLASTIC_HARDENING_COMBINED, error);
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 200.0, 0.0,
                                                     error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 400.0, 0.1,
                                                     error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_cyclic_point(model, 0, 200.0, 0.0,
                                                    error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_cyclic_point(model, 0, 300.0, 0.1,
                                                    error);
            }
        }
    }
    return status == CCX_OK;
}

/*
 * 检查平面应力材料点切线的对称性和非面内条目零值。
 * result：材料点结果；返回值：通过返回 1，否则返回 0。
 */
int plane_stress_tangent_shape_ok(
    const CcxMaterialPointResult *result)
{
    static const int index[3] = {0, 1, 3};
    int a;
    int b;
    int i;
    int j;
    int in_a;

    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            if (fabs(result->tangent[i * 6 + j] -
                     result->tangent[j * 6 + i]) >
                1.0e-8 * fmax(1.0, fabs(result->tangent[i * 6 + j]))) {
                return 0;
            }
        }
    }
    for (i = 0; i < 6; ++i) {
        in_a = 0;
        for (a = 0; a < 3; ++a) {
            if (index[a] == i) {
                in_a = 1;
            }
        }
        if (in_a) {
            continue;
        }
        for (j = 0; j < 6; ++j) {
            if (result->tangent[i * 6 + j] != 0.0 ||
                result->tangent[j * 6 + i] != 0.0) {
                return 0;
            }
        }
    }
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            i = index[a];
            j = index[b];
            if (!isfinite(result->tangent[i * 6 + j])) {
                return 0;
            }
        }
    }
    return 1;
}

/*
 * 计算矩阵与向量乘积的最大绝对分量。
 * matrix：count*count 行主序矩阵；vector：count 长度向量；count：矩阵维数。
 * 返回值：各分量绝对值的最大值，用于检查沙漏刚度对刚体和线性场的零作用。
 */
double max_matrix_vector_residual(const double *matrix,
                                         const double *vector, int count)
{
    double maximum = 0.0;
    int i;
    int j;

    for (i = 0; i < count; ++i) {
        double value = 0.0;
        for (j = 0; j < count; ++j) {
            value += matrix[(size_t)i * (size_t)count + (size_t)j] *
                     vector[j];
        }
        if (fabs(value) > maximum) {
            maximum = fabs(value);
        }
    }
    return maximum;
}

/*
 * 计算向量关于对称矩阵的二次型。
 * matrix：count*count 行主序矩阵；vector：count 长度向量；count：矩阵维数。
 * 返回值：v^T K v，用于核对沙漏模态的稳定能量。
 */
double matrix_quadratic_form(const double *matrix,
                                    const double *vector, int count)
{
    double energy = 0.0;
    int i;
    int j;

    for (i = 0; i < count; ++i) {
        double value = 0.0;
        for (j = 0; j < count; ++j) {
            value += matrix[(size_t)i * (size_t)count + (size_t)j] *
                     vector[j];
        }
        energy += vector[i] * value;
    }
    return energy;
}

/*
 * 构造轴对称厚壁圆筒内压塑性输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：CAX4、CAX4R、CAX8 或
 * CAX8R。返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 圆筒内半径 1、外半径 2、高度 1：四节点类型使用 4 个径向单元，八节点类型
 * 使用 2 个径向单元；底边轴向约束、顶边自由，内表面 EINNER 施加 P4 压力 110；
 * 材料为各向同性 J2 塑性 E=200000、ν=0.3、屈服应力 200+1000*εp；分析步为
 * *STATIC,DIRECT 十增量并写出 S、E、PEEQ 打印和文件输出。
 */
int build_axisym_cylinder_plastic_case(char *buffer, size_t size,
                                              const char *element_type)
{
    CcxElementType type;
    const CcxElementTypeInfo *info;
    char mesh[2048];
    size_t used = 0;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL) {
        return 0;
    }
    if (info->family == CCX_SHAPE_QUAD4) {
        if (!append_format(
                mesh, sizeof(mesh), &used,
                "*NODE,NSET=NALL\n"
                "1,1,0\n2,1.25,0\n3,1.5,0\n4,1.75,0\n5,2,0\n"
                "6,1,1\n7,1.25,1\n8,1.5,1\n9,1.75,1\n10,2,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n"
                "1,1,2,7,6\n2,2,3,8,7\n3,3,4,9,8\n4,4,5,10,9\n"
                "*NSET,NSET=NBOT\n1,2,3,4,5\n"
                "*ELSET,ELSET=EINNER\n1\n",
                element_type)) {
            return 0;
        }
    } else if (info->family == CCX_SHAPE_QUAD8) {
        if (!append_format(
                mesh, sizeof(mesh), &used,
                "*NODE,NSET=NALL\n"
                "1,1,0\n2,1.5,0\n3,1.5,1\n4,1,1\n5,1.25,0\n"
                "6,1.5,0.5\n7,1.25,1\n8,1,0.5\n9,2,0\n10,2,1\n"
                "11,1.75,0\n12,2,0.5\n13,1.75,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n"
                "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n"
                "*NSET,NSET=NBOT\n1,2,5,9,11\n"
                "*ELSET,ELSET=EINNER\n1\n",
                element_type)) {
            return 0;
        }
    } else {
        return 0;
    }
    return build_2d_case(
        buffer, size, mesh,
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n",
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.0\n",
        "*BOUNDARY\nNBOT,2,2\n", "", "", "*STATIC,DIRECT",
        "0.05,1.,0.05,0.05", "", "*DLOAD\nEINNER,P4,110.\n",
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n",
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n");
}
