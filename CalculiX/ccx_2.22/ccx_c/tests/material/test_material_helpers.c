#include "test_material_common.h"

/*
 * 构造二维实体恒定轴力 Norton 蠕变输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：二维实体类型名；
 * material_block：材料与初始条件文本；total_force：施加的总轴向力（非轴对称
 * 为右边界总 x 力，轴对称为顶边总 y 力）；increments：固定增量数；
 * step_extra_block：分析步内附加文本；print_block、file_block：输出文本。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 网格和单元连接沿用 build_2d_type_case 的二维单轴网格；非轴对称模型在
 * LEFT 固定 x、BOT 固定 y，右边界按线性或二次边的一致节点力加载；轴对称模型
 * 在 BOT 固定轴向，顶边按 2*pi*r 一致节点力加载。载荷使用常数振幅 A1，
 * 使整个固定增量蠕变过程保持恒定轴力。
 */
int build_2d_type_creep_load_case(char *buffer, size_t size,
                                         const char *element_type,
                                         const char *material_block,
                                         double total_force, int increments,
                                         const char *step_extra_block,
                                         const char *print_block,
                                         const char *file_block)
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
    char mesh[2048];
    char boundary[512];
    char cload[512];
    char static_line[128];
    size_t used = 0;
    size_t cload_used = 0;
    int axisymmetric;
    double dt;
    int quadratic;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 2 || increments <= 0) {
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
        quadratic = 0;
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
        quadratic = 1;
    } else {
        return 0;
    }
    if (!append_format(cload, sizeof(cload), &cload_used,
                       "*CLOAD,AMPLITUDE=A1\n")) {
        return 0;
    }
    if (axisymmetric) {
        if (!quadratic) {
            if (!append_format(cload, sizeof(cload), &cload_used,
                               "4,2,%.17g\n3,2,%.17g\n",
                               total_force * 4.0 / 9.0,
                               total_force * 5.0 / 9.0)) {
                return 0;
            }
        } else if (!append_format(cload, sizeof(cload), &cload_used,
                                  "4,2,%.17g\n7,2,%.17g\n3,2,%.17g\n",
                                  total_force / 9.0,
                                  total_force * 2.0 / 3.0,
                                  total_force * 2.0 / 9.0)) {
            return 0;
        }
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=TOP\n%s\n",
                           nodes, element_type, elements, bottom_axisym,
                           top_axisym)) {
            return 0;
        }
        snprintf(boundary, sizeof(boundary), "*BOUNDARY\nBOT,2,2\n");
    } else {
        if (!quadratic) {
            if (!append_format(cload, sizeof(cload), &cload_used,
                               "2,1,%.17g\n3,1,%.17g\n",
                               total_force * 0.5, total_force * 0.5)) {
                return 0;
            }
        } else if (!append_format(cload, sizeof(cload), &cload_used,
                                  "2,1,%.17g\n6,1,%.17g\n3,1,%.17g\n",
                                  total_force / 6.0,
                                  total_force * 2.0 / 3.0,
                                  total_force / 6.0)) {
            return 0;
        }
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
                 "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n");
    }
    dt = 1.0 / (double)increments;
    snprintf(static_line, sizeof(static_line), "%.17g,1.,%.17g,%.17g", dt,
             dt, dt);
    return build_2d_case(
        buffer, size, mesh, material_block,
        axisymmetric ? axisym_quad_section_2d : plane_strip_section_2d,
        boundary, "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n", "",
        "*STATIC,DIRECT", static_line, cload, step_extra_block,
        print_block, file_block);
}

/*
 * 计算二维实体常轴力 Norton 蠕变在给定固定增量下的解析状态。
 * family：0 表示平面应变 CPE（自由横向、εzz=0），1 表示平面应力 CPS
 * （自由横向），2 表示轴对称 CAX（径向自由、轴向应力单轴），3 表示平面应变
 * CPE 且横向 y 与平面外 z 总应变均固定为零；sigma：恒定轴向应力；young、
 * poisson：弹性常数；a、n、m：Norton 蠕变参数；increments：固定增量数；
 * dt：时间增量；stress、strain：输出最终六分量应力和总应变。
 * family=0 按 σyy=0、εzz=0 的增量关系 Δs=-E*Δλ*n_zz 与
 * q=sqrt(σ²-σs+s²) 逐步二分求解 σzz=s；family=1/2 按单轴应力蠕变 λ 增量
 * 解析累加；family=3 按 Δs=0.5EΔλ/(1-ν) 与 q=σ-s 逐步二分求解横向应力。
 * 无返回值，结果写入 stress 与 strain。
 */
void creep_reference_state(int family, double sigma, double young,
                                  double poisson, double a, double n,
                                  double m, int increments, double dt,
                                  double stress[6], double strain[6])
{
    double s = (family == 0) ? poisson * sigma : 0.0;
    double lambda = 0.0;
    double c0 = 0.0;
    double c1 = 0.0;
    double c2 = 0.0;
    double time;
    double time_factor;
    double delta;
    double q = 0.0;
    double n0;
    double n1;
    double n2;
    double lo;
    double hi;
    double mid;
    double residual;
    double lateral_factor;
    int step;
    int i;

    lateral_factor = 0.5 * young / (1.0 - poisson);
    if (family == 3) {
        s = poisson / (1.0 - poisson) * sigma;
        q = sigma - s;
    }
    for (step = 1; step <= increments; ++step) {
        time = (double)step * dt;
        if (time > 0.0) {
            time_factor = pow(time, m);
        } else {
            time_factor = (m == 0.0) ? 1.0 : 0.0;
        }
        if (family == 3) {
            lo = 0.0;
            hi = q;
            for (i = 0; i < 200; ++i) {
                mid = 0.5 * (lo + hi);
                residual = mid - q + lateral_factor * a * pow(mid, n) *
                                          time_factor * dt;
                if (residual > 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            delta = (q - 0.5 * (lo + hi)) / lateral_factor;
            c0 += delta;
            c1 -= 0.5 * delta;
            c2 -= 0.5 * delta;
            lambda += delta;
            q = 0.5 * (lo + hi);
        } else if (family == 0) {
            lo = s;
            hi = 0.5 * sigma;
            for (i = 0; i < 200; ++i) {
                mid = 0.5 * (lo + hi);
                q = sqrt(sigma * sigma - sigma * mid + mid * mid);
                n2 = (2.0 * mid - sigma) / (2.0 * q);
                delta = a * pow(q, n) * time_factor * dt;
                residual = mid - s + young * delta * n2;
                if (residual > 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            s = 0.5 * (lo + hi);
            q = sqrt(sigma * sigma - sigma * s + s * s);
            n0 = (2.0 * sigma - s) / (2.0 * q);
            n1 = -(sigma + s) / (2.0 * q);
            n2 = (2.0 * s - sigma) / (2.0 * q);
            delta = a * pow(q, n) * time_factor * dt;
            lambda += delta;
            c0 += delta * n0;
            c1 += delta * n1;
            c2 += delta * n2;
        } else {
            delta = a * pow(sigma, n) * time_factor * dt;
            lambda += delta;
        }
    }
    memset(stress, 0, 6 * sizeof(*stress));
    memset(strain, 0, 6 * sizeof(*strain));
    if (family == 0) {
        stress[0] = sigma;
        stress[2] = s;
        strain[0] = (sigma - poisson * s) / young + c0;
        strain[1] = (-poisson * (sigma + s)) / young + c1;
        strain[2] = (s - poisson * sigma) / young + c2;
    } else if (family == 1) {
        stress[0] = sigma;
        strain[0] = sigma / young + lambda;
        strain[1] = -poisson * sigma / young - 0.5 * lambda;
        strain[2] = strain[1];
    } else if (family == 2) {
        stress[1] = sigma;
        strain[0] = -poisson * sigma / young - 0.5 * lambda;
        strain[1] = sigma / young + lambda;
        strain[2] = strain[0];
    } else {
        s = sigma - q;
        stress[0] = sigma;
        stress[1] = s;
        stress[2] = s;
        strain[0] = (sigma - 2.0 * poisson * s) / young + c0;
        strain[1] = 0.0;
        strain[2] = 0.0;
    }
}

/*
 * 计算二维蠕变结果积分点应力/应变相对解析场的最大归一化误差。
 * result：静力结果；model：模型；stress、strain：解析六分量应力和总应变；
 * stress_error、strain_error：输出最大相对误差。
 * 返回值：无。每个分量以 max(1,|解析值|) 归一化。
 */
void creep_ip_field_error(const CcxStaticResult *result,
                                 const CcxModel *model,
                                 const double stress[6],
                                 const double strain[6],
                                 double *stress_error, double *strain_error)
{
    double max_stress = 0.0;
    double max_strain = 0.0;
    ccx_int e;
    int ip;
    int j;

    for (e = 0; e < model->element_count; ++e) {
        ccx_int offset = result->element_ip_offset[e];
        int count = result->element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            size_t index = ((size_t)offset + (size_t)ip) * 6;
            for (j = 0; j < 6; ++j) {
                double scale = fmax(1.0, fabs(stress[j]));
                double error =
                    fabs(result->element_stress[index + (size_t)j] -
                         stress[j]) /
                    scale;
                max_stress = fmax(max_stress, error);
                scale = fmax(1.0, fabs(strain[j]));
                error = fabs(result->element_strain[index + (size_t)j] -
                             strain[j]) /
                        scale;
                max_strain = fmax(max_strain, error);
            }
        }
    }
    *stress_error = max_stress;
    *strain_error = max_strain;
}

/*
 * 计算二维蠕变结果节点外推应力/应变相对均匀解析场的最大归一化误差。
 * result：静力结果；model：模型；stress、strain：均匀解析场；stress_error、
 * strain_error：输出最大相对误差。返回值：无。
 */
void creep_nodal_field_error(const CcxStaticResult *result,
                                    const CcxModel *model,
                                    const double stress[6],
                                    const double strain[6],
                                    double *stress_error,
                                    double *strain_error)
{
    double max_stress = 0.0;
    double max_strain = 0.0;
    ccx_int node;
    int j;

    for (node = 0; node < model->node_count; ++node) {
        ccx_int e;
        int connected = 0;
        for (e = 0; e < model->element_count && !connected; ++e) {
            int k;
            for (k = 0; k < model->elements[e].node_count; ++k) {
                if (model->elements[e].node_index[k] == node) {
                    connected = 1;
                    break;
                }
            }
        }
        if (!connected) {
            continue;
        }
        for (j = 0; j < 6; ++j) {
            double scale = fmax(1.0, fabs(stress[j]));
            double error =
                fabs(result->nodal_stress[(size_t)node * 6 + (size_t)j] -
                     stress[j]) /
                scale;
            max_stress = fmax(max_stress, error);
            scale = fmax(1.0, fabs(strain[j]));
            error = fabs(result->nodal_strain[(size_t)node * 6 + (size_t)j] -
                         strain[j]) /
                    scale;
            max_strain = fmax(max_strain, error);
        }
    }
    *stress_error = max_stress;
    *strain_error = max_strain;
}

/*
 * 计算均匀应变场二维模型节点位移与解析位移的最大绝对误差。
 * model：模型；result：静力结果；strain：均匀总应变（xx 对应水平/径向，
 * yy 对应竖向/轴向）；返回值：最大绝对位移误差。
 * 平面/轴对称均满足 u_x=εxx*x（轴对称为 u_r=εrr*r）与 u_y=εyy*y。
 */
double creep_displacement_error(const CcxModel *model,
                                       const CcxStaticResult *result,
                                       const double strain[6])
{
    double max_error = 0.0;
    ccx_int node;

    for (node = 0; node < model->node_count; ++node) {
        ccx_int e;
        int connected = 0;
        double ux;
        double uy;
        double expected_x;
        double expected_y;
        for (e = 0; e < model->element_count && !connected; ++e) {
            int k;
            for (k = 0; k < model->elements[e].node_count; ++k) {
                if (model->elements[e].node_index[k] == node) {
                    connected = 1;
                    break;
                }
            }
        }
        if (!connected) {
            continue;
        }
        ux = result->displacements[(size_t)node * 3];
        uy = result->displacements[(size_t)node * 3 + 1];
        expected_x = strain[0] * model->nodes[node].xyz[0];
        expected_y = strain[1] * model->nodes[node].xyz[1];
        max_error = fmax(max_error, fabs(ux - expected_x));
        max_error = fmax(max_error, fabs(uy - expected_y));
    }
    return max_error;
}

/*
 * 累加二维模型所有节点的反力分量。
 * result：静力结果；model：模型；sum_x、sum_y：输出 x、y（轴对称径向、轴向）
 * 反力总和。返回值：无。
 */
void creep_reaction_sums(const CcxModel *model,
                                const CcxStaticResult *result,
                                double *sum_x, double *sum_y)
{
    double sx = 0.0;
    double sy = 0.0;
    ccx_int node;

    for (node = 0; node < model->node_count; ++node) {
        sx += result->reactions[(size_t)node * 3];
        sy += result->reactions[(size_t)node * 3 + 1];
    }
    *sum_x = sx;
    *sum_y = sy;
}

/*
 * 构造二维实体恒定轴向应变的 Norton 蠕变输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：二维实体类型名；
 * material_block：材料文本；axial_strain：单位长度上的轴向总应变；increments：
 * 固定增量数；fix_lateral：非零时对所有节点固定横向位移（平面应变单轴应变），
 * 仅对 CPE 类型生效；step_extra_block、print_block、file_block：附加文本。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 非轴对称在 LEFT 固定 x、BOT 固定 y，右边界按常数振幅 A1 施加轴向位移；
 * 轴对称在 BOT 固定轴向，顶边按常数振幅 A1 施加轴向位移，径向自由。
 */
int build_2d_type_creep_disp_case(char *buffer, size_t size,
                                         const char *element_type,
                                         const char *material_block,
                                         double axial_strain, int increments,
                                         int fix_lateral,
                                         const char *step_extra_block,
                                         const char *print_block,
                                         const char *file_block)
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
    char mesh[2048];
    char boundary[512];
    char static_line[128];
    size_t used = 0;
    int axisymmetric;
    double dt;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 2 || increments <= 0) {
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
                 "*BOUNDARY,AMPLITUDE=A1\nBOT,2,2\nTOP,2,2,%.17g\n",
                 axial_strain);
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
        if (fix_lateral) {
            snprintf(boundary, sizeof(boundary),
                     "*BOUNDARY,AMPLITUDE=A1\nLEFT,1,1\nNALL,2,2\n"
                     "RIGHT,1,1,%.17g\n",
                     axial_strain);
        } else {
            snprintf(boundary, sizeof(boundary),
                     "*BOUNDARY,AMPLITUDE=A1\nLEFT,1,1\nBOT,2,2\n"
                     "RIGHT,1,1,%.17g\n",
                     axial_strain);
        }
    }
    dt = 1.0 / (double)increments;
    snprintf(static_line, sizeof(static_line), "%.17g,1.,%.17g,%.17g", dt,
             dt, dt);
    return build_2d_case(
        buffer, size, mesh, material_block,
        axisymmetric ? axisym_quad_section_2d : plane_strip_section_2d,
        boundary, "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n", "",
        "*STATIC,DIRECT", static_line, "", step_extra_block, print_block,
        file_block);
}

/*
 * 计算二维实体恒定轴向总应变 Norton 蠕变的解析状态。
 * family：0 表示平面应变 CPE（横向和平面外总应变固定为零），1 表示平面应力
 * CPS（横向自由），2 表示轴对称 CAX（径向自由）；axial_strain：固定的轴向
 * 总应变；young、poisson：弹性常数；a、n、m：Norton 参数；increments、dt：
 * 固定增量数和时间增量；stress、strain：输出最终应力和总应变。
 * 平面应变固定横向按 q_new=q_old-3G*Δλ 与 σ、s 的弹性增量关系递推；平面应力
 * 和轴对称按单轴应力下固定轴向总应变 σ/E+λ=ε0 逐步二分求 σ。无返回值。
 */
void creep_reference_strain_control(int family, double axial_strain,
                                           double young, double poisson,
                                           double a, double n, double m,
                                           int increments, double dt,
                                           double stress[6], double strain[6])
{
    double shear = young / (2.0 * (1.0 + poisson));
    double sigma = 0.0;
    double s = 0.0;
    double q = 0.0;
    double lambda = 0.0;
    double time;
    double time_factor;
    double delta;
    double lo;
    double hi;
    double mid;
    double residual;
    int step;
    int i;

    if (family == 0) {
        sigma = young * (1.0 - poisson) /
                ((1.0 + poisson) * (1.0 - 2.0 * poisson)) * axial_strain;
        s = poisson / (1.0 - poisson) * sigma;
        q = sigma - s;
    }
    for (step = 1; step <= increments; ++step) {
        time = (double)step * dt;
        if (time > 0.0) {
            time_factor = (m == 0.0) ? 1.0 : pow(time, m);
        } else {
            time_factor = (m == 0.0) ? 1.0 : 0.0;
        }
        if (family == 0) {
            lo = 0.0;
            hi = q;
            for (i = 0; i < 200; ++i) {
                mid = 0.5 * (lo + hi);
                residual = mid - q + 3.0 * shear * a * pow(mid, n) *
                                          time_factor * dt;
                if (residual > 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            q = 0.5 * (lo + hi);
            delta = (sigma - s - q) / (3.0 * shear);
            sigma -= 2.0 * shear * delta;
            s += shear * delta;
        } else {
            lo = 0.0;
            hi = young * axial_strain;
            for (i = 0; i < 200; ++i) {
                mid = 0.5 * (lo + hi);
                residual = mid / young + lambda +
                           a * pow(mid, n) * time_factor * dt - axial_strain;
                if (residual > 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            sigma = 0.5 * (lo + hi);
            lambda += a * pow(sigma, n) * time_factor * dt;
        }
    }
    memset(stress, 0, 6 * sizeof(*stress));
    memset(strain, 0, 6 * sizeof(*strain));
    if (family == 0) {
        stress[0] = sigma;
        stress[2] = s;
        strain[0] = axial_strain;
    } else if (family == 1) {
        stress[0] = sigma;
        strain[0] = axial_strain;
        strain[1] = -poisson * sigma / young - 0.5 * lambda;
        strain[2] = strain[1];
    } else {
        stress[1] = sigma;
        strain[1] = axial_strain;
        strain[0] = -poisson * sigma / young - 0.5 * lambda;
        strain[2] = strain[0];
    }
}

/*
 * 构造轴对称厚壁圆筒内压 Norton 蠕变输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：CAX4、CAX4R、CAX8 或
 * CAX8R；material_block：蠕变材料文本。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 圆筒内半径 1、外半径 2、高度 1：四节点类型使用 4 个径向单元，八节点类型
 * 使用 2 个径向单元；底边轴向约束、顶边自由，内表面 EINNER 施加常数振幅
 * 的 P4 压力 110；分析步为 *STATIC,DIRECT 二十固定增量。
 */
int build_axisym_cylinder_creep_case(char *buffer, size_t size,
                                            const char *element_type,
                                            const char *material_block)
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
        buffer, size, mesh, material_block,
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.0\n",
        "*BOUNDARY\nNBOT,2,2\n",
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n", "", "*STATIC,DIRECT",
        "0.05,1.,0.05,0.05", "",
        "*DLOAD,AMPLITUDE=A1\nEINNER,P4,110.\n",
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n",
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n");
}
