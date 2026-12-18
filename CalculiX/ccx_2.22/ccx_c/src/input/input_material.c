/*
 * 输入解析：input_material 源文件。
 */

#include "input_internal.h"
#include "material.h"

/*
 * 比较两个名称，忽略大小写和空白字符，用于 Johnson-Cook 等带空格选项值。
 * left、right：待比较字符串。返回值：忽略空白和大小写后完全相同且非空
 * 返回 1，否则返回 0。不修改任何状态。
 */
static int input_compact_name_equal(const char *left, const char *right)
{
    int compared = 0;

    if (left == NULL || right == NULL) {
        return 0;
    }
    for (;;) {
        while (*left != '\0' && isspace((unsigned char)*left)) {
            ++left;
        }
        while (*right != '\0' && isspace((unsigned char)*right)) {
            ++right;
        }
        if (*left == '\0' || *right == '\0') {
            return *left == *right && compared != 0;
        }
        if (tolower((unsigned char)*left) != tolower((unsigned char)*right)) {
            return 0;
        }
        compared = 1;
        ++left;
        ++right;
    }
}

/*
 * 返回 *ELASTIC 类型对应的名称文本。
 * elastic_type：CcxElasticType 数值。
 * 返回值：各向同性、各向异性、正交各向异性或工程常数的固定名称字符串；
 * 未知类型返回 "UNKNOWN"。该函数只用于错误信息，不修改任何状态。
 */
const char *input_elastic_type_name(int elastic_type)
{
    switch (elastic_type) {
    case CCX_ELASTIC_ISOTROPIC:
        return "ISOTROPIC";
    case CCX_ELASTIC_ANISOTROPIC:
        return "ANISOTROPIC";
    case CCX_ELASTIC_ORTHOTROPIC:
        return "ORTHOTROPIC";
    case CCX_ELASTIC_ENGINEERING:
        return "ENGINEERING CONSTANTS";
    default:
        return "UNKNOWN";
    }
}

/*
 * 把当前 *ELASTIC 块累计的无温度各向异性常数写入材料。
 * state：解析器状态，使用 elastic_type 与 elastic_pending；error：错误对象。
 * 返回值：成功返回 CCX_OK，类型不支持或模型校验失败返回相应错误码。
 */
static int elastic_store_constants(CcxParserState *state, CcxError *error)
{
    switch (state->elastic_type) {
    case CCX_ELASTIC_ANISOTROPIC:
        return ccx_model_set_elastic_anisotropic(
            state->model, state->active_material, state->elastic_pending,
            error);
    case CCX_ELASTIC_ORTHOTROPIC:
        return ccx_model_set_elastic_orthotropic(
            state->model, state->active_material, state->elastic_pending,
            error);
    case CCX_ELASTIC_ENGINEERING:
        return ccx_model_set_elastic_engineering(
            state->model, state->active_material, state->elastic_pending,
            error);
    default:
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "不支持的 *ELASTIC 温度数据常数类型：%s",
                      input_elastic_type_name(state->elastic_type));
        return error->code;
    }
}

/*
 * 把当前 *ELASTIC 块累计的一个温度相关各向异性常数点写入材料。
 * state：解析器状态，使用 elastic_type 与 elastic_pending；temperature：
 * 数据点温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，类型不支持或模型校验失败返回相应错误码。
 */
static int elastic_store_point(CcxParserState *state, double temperature,
                               CcxError *error)
{
    switch (state->elastic_type) {
    case CCX_ELASTIC_ANISOTROPIC:
        return ccx_model_add_elastic_anisotropic_point(
            state->model, state->active_material, state->elastic_pending,
            temperature, error);
    case CCX_ELASTIC_ORTHOTROPIC:
        return ccx_model_add_elastic_orthotropic_point(
            state->model, state->active_material, state->elastic_pending,
            temperature, error);
    case CCX_ELASTIC_ENGINEERING:
        return ccx_model_add_elastic_engineering_point(
            state->model, state->active_material, state->elastic_pending,
            temperature, error);
    default:
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "不支持的 *ELASTIC 温度数据常数类型：%s",
                      input_elastic_type_name(state->elastic_type));
        return error->code;
    }
}

/*
 * 解析一行 *ELASTIC 数据：弹性模量和泊松比，可选温度列。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 * 各向同性时两字段行定义常值弹性常数；三字段行定义温度相关数据点，要求
 * 数据点温度严格递增且同一 *ELASTIC 块内不能混用常值行和温度相关行。
 * 各向异性（21 个常数）、正交各向异性（9 个刚度常数）和工程常数
 * （9 个常数）按数据行顺序累计，达到所需常数个数后一次写入模型；常数个数
 * 超出所需值按含温度列或多余字段明确拒绝。工程常数的顺序为
 * E1,E2,E3,nu12,nu13,nu23,G12,G13,G23，温度列紧跟在 G23 之后，旧程序
 * 的 8+1 两行格式（第二行 G23[,温度]）与单行 9 常数格式均支持。
 */
int parse_elastic_data(CcxParserState *state, char *fields[], int count)
{
    const CcxMaterial *material;
    double young;
    double poisson;
    double temperature;
    double value;
    int i;
    int status;

    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 前缺少 *MATERIAL");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (state->elastic_type != CCX_ELASTIC_ISOTROPIC) {
        const char *type_name = input_elastic_type_name(state->elastic_type);
        int remaining;
        int constant_count;
        int has_temperature = 0;
        double point_temperature = 0.0;

        if (state->block_data_count == 0 && material->elastic_defined &&
            state->elastic_points_completed == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料弹性常数重复定义：%s", material->name);
            return state->error->code;
        }
        remaining = state->elastic_required - state->elastic_pending_count;
        if (count <= 0) {
            ccx_error_set(
                state->error, CCX_ERR_UNSUPPORTED, state->line,
                "*ELASTIC,TYPE=%s 需要 %d 个弹性常数",
                type_name, state->elastic_required);
            return state->error->code;
        }
        if (count > remaining + 1) {
            ccx_error_set(
                state->error, CCX_ERR_UNSUPPORTED, state->line,
                "*ELASTIC,TYPE=%s 只接受 %d 个弹性常数，"
                "温度列必须紧跟在最后一个常数之后",
                type_name, state->elastic_required);
            return state->error->code;
        }
        constant_count = count;
        if (count == remaining + 1) {
            has_temperature = 1;
            constant_count = remaining;
        }
        for (i = 0; i < constant_count; ++i) {
            if (!ccx_parse_double(fields[i], &value)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*ELASTIC 参数必须为有限数");
                return state->error->code;
            }
            state->elastic_pending[state->elastic_pending_count++] = value;
        }
        if (has_temperature) {
            if (!ccx_parse_double(fields[constant_count],
                                  &point_temperature) ||
                !isfinite(point_temperature)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*ELASTIC 温度列必须为有限数");
                return state->error->code;
            }
        }
        if (state->elastic_pending_count < state->elastic_required) {
            return CCX_OK;
        }
        if (has_temperature) {
            if (state->elastic_temperature_data == -1) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "材料不能混合常值和温度相关弹性数据：%s",
                              material->name);
                return state->error->code;
            }
            status = elastic_store_point(state, point_temperature,
                                         state->error);
            if (status == CCX_OK) {
                state->elastic_temperature_data = 1;
            }
        } else {
            if (state->elastic_temperature_data == 1) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "材料不能混合常值和温度相关弹性数据：%s",
                              material->name);
                return state->error->code;
            }
            if (state->elastic_points_completed > 0) {
                ccx_error_set(
                    state->error, CCX_ERR_UNSUPPORTED, state->line,
                    "*ELASTIC,TYPE=%s 只接受 %d 个弹性常数的一组无温度数据",
                    type_name, state->elastic_required);
                return state->error->code;
            }
            status = elastic_store_constants(state, state->error);
            if (status == CCX_OK) {
                state->elastic_temperature_data = -1;
            }
        }
        if (status == CCX_OK) {
            ++state->elastic_points_completed;
            state->elastic_pending_count = 0;
            memset(state->elastic_pending, 0,
                   sizeof(state->elastic_pending));
        }
        stamp_error_line(state);
        return status;
    }
    if (count < 2 || count > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 需要 E,nu 或 E,nu,温度");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &young) ||
        !ccx_parse_double(fields[1], &poisson) ||
        (count == 3 && !ccx_parse_double(fields[2], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 参数必须为有限数");
        return state->error->code;
    }
    if (state->block_data_count == 0 && material->elastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料弹性常数重复定义：%s", material->name);
        return state->error->code;
    }
    if (count == 2) {
        if (material->elastic_temperature_dependent) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料不能混合常值和温度相关弹性数据：%s",
                          material->name);
            return state->error->code;
        }
        status = ccx_model_set_elastic(state->model, state->active_material,
                                       young, poisson, state->error);
    } else {
        status = ccx_model_add_elastic_point(
            state->model, state->active_material, young, poisson,
            temperature, state->error);
    }
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *PLASTIC 数据：屈服应力、等效塑性应变和可选温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或数值无效返回相应错误码。
 * count 为 2 表示无温度列常值曲线，为 3 表示第三个字段为温度。
 */
int parse_plastic_data(CcxParserState *state, char *fields[], int count)
{
    double yield_stress;
    double plastic_strain;
    double temperature = 0.0;
    double values[6];
    int thermal_defined;
    int i;
    int status;

    if (state->active_material >= 0 &&
        state->active_material < state->model->material_count &&
        state->model->materials[state->active_material].plastic_hardening ==
            CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        if (count < 4 || count > 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*PLASTIC,HARDENING=JOHNSON COOK 需要 "
                          "A,B,n,m[,Tmelt[,Ttransition]] 共 4 到 6 个字段");
            return state->error->code;
        }
        if (state->block_data_count != 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*PLASTIC,HARDENING=JOHNSON COOK 只接受一行数据");
            return state->error->code;
        }
        for (i = 0; i < count; ++i) {
            if (!ccx_parse_double(fields[i], &values[i])) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "Johnson-Cook *PLASTIC 参数必须为有限数");
                return state->error->code;
            }
        }
        thermal_defined = (count >= 5) ? 1 : 0;
        status = ccx_model_set_johnson_cook(
            state->model, state->active_material, values[0], values[1],
            values[2], values[3], thermal_defined,
            thermal_defined ? values[4] : 0.0,
            (count == 6) ? values[5] : 0.0, state->error);
        stamp_error_line(state);
        return status;
    }
    if (count > 3) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*PLASTIC 每行最多三个字段：屈服应力,等效塑性应变[,温度]");
        return state->error->code;
    }
    if (count < 2 || !ccx_parse_double(fields[0], &yield_stress) ||
        !ccx_parse_double(fields[1], &plastic_strain) ||
        (count == 3 && !ccx_parse_double(fields[2], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PLASTIC 需要屈服应力、等效塑性应变和可选温度三个有限数");
        return state->error->code;
    }
    status = ccx_model_add_plastic_point_temperature(
        state->model, state->active_material, yield_stress, plastic_strain,
        temperature, count == 3, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *RATE DEPENDENT,TYPE=JOHNSON COOK 的一行数据 C,epsdot0。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量、数值或材料状态无效返回相应错误码。
 */
int parse_rate_dependent_data(CcxParserState *state, char *fields[],
                              int count)
{
    double c;
    double epsdot0;
    int status;

    if (state->block_data_count != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RATE DEPENDENT 只接受一行数据 C,epsdot0");
        return state->error->code;
    }
    if (count != 2 || !ccx_parse_double(fields[0], &c) ||
        !ccx_parse_double(fields[1], &epsdot0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RATE DEPENDENT 需要有限字段 C,epsdot0");
        return state->error->code;
    }
    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RATE DEPENDENT 前缺少 *MATERIAL");
        return state->error->code;
    }
    status = ccx_model_set_rate_dependent(state->model,
                                          state->active_material, c,
                                          epsdot0, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *CYCLIC HARDENING 数据：屈服应力、等效塑性应变和可选温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或数值无效返回相应错误码。
 * count 为 2 表示无温度列常值曲线，为 3 表示第三个字段为温度。
 */
int parse_cyclic_data(CcxParserState *state, char *fields[], int count)
{
    double yield_stress;
    double plastic_strain;
    double temperature = 0.0;
    int status;

    if (count > 3) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CYCLIC HARDENING 每行最多三个字段：屈服应力,等效塑性应变[,温度]");
        return state->error->code;
    }
    if (count < 2 || !ccx_parse_double(fields[0], &yield_stress) ||
        !ccx_parse_double(fields[1], &plastic_strain) ||
        (count == 3 && !ccx_parse_double(fields[2], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 需要屈服应力、等效塑性应变和可选温度三个有限数");
        return state->error->code;
    }
    status = ccx_model_add_cyclic_point_temperature(
        state->model, state->active_material, yield_stress, plastic_strain,
        temperature, count == 3, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *CREEP 的 Norton 蠕变数据：A、n、可选 m 和可选温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量或数值无效返回相应错误码。
 * count 为 2 时 m 按 0 处理；count 为 3 时第三个字段为 m；
 * count 为 4 时第三、四个字段为 m 和温度。支持多行温度相关数据。
 */
int parse_creep_data(CcxParserState *state, char *fields[], int count)
{
    double a;
    double n;
    double m = 0.0;
    double temperature = 0.0;
    int status;

    if (count > 4) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CREEP 每行最多四个字段：A,n[,m[,温度]]");
        return state->error->code;
    }
    if (count < 2 || !ccx_parse_double(fields[0], &a) ||
        !ccx_parse_double(fields[1], &n) ||
        (count >= 3 && !ccx_parse_double(fields[2], &m)) ||
        (count == 4 && !ccx_parse_double(fields[3], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CREEP 需要 A、n 和可选 m、温度有限数");
        return state->error->code;
    }
    status = ccx_model_add_creep_point(
        state->model, state->active_material, a, n, m, temperature,
        count == 4, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *MOHR COULOMB 数据：内摩擦角 phi、剪胀角 psi（度）。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，数据行数量、字段数量、数值或角度范围无效返回
 * 相应错误码。本阶段只接受恰好一行两个有限字段，不接受温度列。
 */
int parse_mohr_coulomb_data(CcxParserState *state, char *fields[],
                            int count)
{
    double phi;
    double psi;
    int status;

    if (state->block_data_count != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB 只接受一行数据 phi,psi");
        return state->error->code;
    }
    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB 需要恰好两个字段：phi,psi");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &phi) ||
        !ccx_parse_double(fields[1], &psi)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB 字段必须为有限数");
        return state->error->code;
    }
    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB 前缺少 *MATERIAL");
        return state->error->code;
    }
    status = ccx_model_set_mohr_coulomb(state->model,
                                        state->active_material, phi, psi,
                                        state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *MOHR COULOMB HARDENING 数据：粘聚力、等效塑性应变。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量、数值或材料状态无效返回相应错误码。
 * 本阶段不支持第三温度列，粘聚力与应变必须为非负有限数且按输入顺序追加。
 */
int parse_mohr_hardening_data(CcxParserState *state, char *fields[],
                              int count)
{
    double cohesion;
    double equivalent_plastic_strain;
    int status;

    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB HARDENING 每行需要恰好两个字段："
                      "粘聚力,等效塑性应变");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &cohesion) ||
        !ccx_parse_double(fields[1], &equivalent_plastic_strain)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB HARDENING 字段必须为有限数");
        return state->error->code;
    }
    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB HARDENING 前缺少 *MATERIAL");
        return state->error->code;
    }
    status = ccx_model_add_mohr_hardening_point(
        state->model, state->active_material, cohesion,
        equivalent_plastic_strain, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行或多行 *HYPERELASTIC 模型数据并累计到模型参数。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式、温度依赖、字段数量或数值无效返回错误码。
 * 当累计字段达到当前模型所需数量时调用相应模型设置函数；
 * N=3 的多项式或 Ogden 模型可分两行给出数据。
 */
int parse_hyperelastic_data(CcxParserState *state, char *fields[],
                                   int count)
{
    double parameters[6];
    double coefficients[9];
    double mu[3];
    double alpha[3];
    double d[3];
    double value;
    int coefficient_count;
    int i;
    int status;

    if (state->hyperelastic_pending_count + count >
        state->hyperelastic_required) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "当前实现只支持无温度依赖的 *HYPERELASTIC 数据");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (!ccx_parse_double(fields[i], &value)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERELASTIC 参数必须为有限数");
            return state->error->code;
        }
        state->hyperelastic_pending[state->hyperelastic_pending_count + i] =
            value;
    }
    state->hyperelastic_pending_count += count;
    if (state->hyperelastic_pending_count != state->hyperelastic_required) {
        return CCX_OK;
    }
    memset(parameters, 0, sizeof(parameters));
    memset(coefficients, 0, sizeof(coefficients));
    memset(mu, 0, sizeof(mu));
    memset(alpha, 0, sizeof(alpha));
    memset(d, 0, sizeof(d));
    switch (state->hyperelastic_model) {
    case 1:
    case 2:
    case 3:
    case 4:
        for (i = 0; i < state->hyperelastic_required; ++i) {
            parameters[i] = state->hyperelastic_pending[i];
        }
        /*
         * 与旧程序一致：缺省或零体积系数按初始剪切模量的 0.1 倍数关系
         * 替换（D_i=(0.1/um)^i），负值或非有限值仍交由模型设置校验拒绝。
         */
        if (state->hyperelastic_model == 1) {
            double um = 2.0 * parameters[0];
            if (um > 0.0 && fabs(parameters[1]) < 1.0e-10) {
                parameters[1] = 0.1 / um;
            }
        } else if (state->hyperelastic_model == 2) {
            double um = 2.0 * (parameters[0] + parameters[1]);
            if (um > 0.0 && fabs(parameters[2]) < 1.0e-10) {
                parameters[2] = 0.1 / um;
            }
        } else if (state->hyperelastic_model == 3) {
            double um = 2.0 * parameters[0];
            if (um > 0.0) {
                for (i = 3; i < 6; ++i) {
                    if (fabs(parameters[i]) < 1.0e-10) {
                        int power = i - 2;
                        double base = 0.1 / um;
                        double value = 1.0;
                        int k;
                        for (k = 0; k < power; ++k) {
                            value *= base;
                        }
                        parameters[i] = value;
                    }
                }
            }
        } else {
            double um = parameters[0];
            if (um > 0.0 && fabs(parameters[2]) < 1.0e-10) {
                parameters[2] = 0.1 / um;
            }
        }
        status = ccx_model_set_hyperelastic(
            state->model, state->active_material,
            state->hyperelastic_model, parameters,
            state->hyperelastic_required, state->error);
        break;
    case 5:
        for (i = 0; i < state->hyperelastic_order; ++i) {
            mu[i] = state->hyperelastic_pending[2 * i];
            alpha[i] = state->hyperelastic_pending[2 * i + 1];
            d[i] = state->hyperelastic_pending[2 * state->hyperelastic_order + i];
        }
        if (mu[0] + (state->hyperelastic_order > 1 ? mu[1] : 0.0) +
                (state->hyperelastic_order > 2 ? mu[2] : 0.0) >
            0.0) {
            double um = mu[0] + (state->hyperelastic_order > 1 ? mu[1] : 0.0) +
                        (state->hyperelastic_order > 2 ? mu[2] : 0.0);
            double base = 0.1 / um;
            double value = 1.0;
            for (i = 0; i < state->hyperelastic_order; ++i) {
                value *= base;
                if (fabs(d[i]) < 1.0e-10) {
                    d[i] = value;
                }
            }
        }
        status = ccx_model_set_hyperelastic_ogden(
            state->model, state->active_material,
            state->hyperelastic_order, mu, alpha, d, state->error);
        break;
    case 6:
        coefficient_count = (state->hyperelastic_order == 2) ? 5 : 9;
        for (i = 0; i < coefficient_count; ++i) {
            coefficients[i] = state->hyperelastic_pending[i];
        }
        for (i = 0; i < state->hyperelastic_order; ++i) {
            d[i] = state->hyperelastic_pending[coefficient_count + i];
        }
        {
            double um = 2.0 * (coefficients[0] + coefficients[1]);
            if (um > 0.0) {
                double base = 0.1 / um;
                double value = 1.0;
                for (i = 0; i < state->hyperelastic_order; ++i) {
                    value *= base;
                    if (fabs(d[i]) < 1.0e-10) {
                        d[i] = value;
                    }
                }
            }
        }
        status = ccx_model_set_hyperelastic_polynomial(
            state->model, state->active_material,
            state->hyperelastic_order, 0, coefficients, d, state->error);
        break;
    case 7:
        coefficients[0] = state->hyperelastic_pending[0];
        if (state->hyperelastic_order >= 2) {
            coefficients[2] = state->hyperelastic_pending[1];
        }
        if (state->hyperelastic_order >= 3) {
            coefficients[5] = state->hyperelastic_pending[2];
        }
        for (i = 0; i < state->hyperelastic_order; ++i) {
            d[i] = state->hyperelastic_pending[state->hyperelastic_order + i];
        }
        {
            double um = 2.0 * coefficients[0];
            if (um > 0.0) {
                double base = 0.1 / um;
                double value = 1.0;
                for (i = 0; i < state->hyperelastic_order; ++i) {
                    value *= base;
                    if (fabs(d[i]) < 1.0e-10) {
                        d[i] = value;
                    }
                }
            }
        }
        status = ccx_model_set_hyperelastic_polynomial(
            state->model, state->active_material,
            state->hyperelastic_order, 1, coefficients, d, state->error);
        break;
    default:
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "内部超弹性模型编号无效");
        status = state->error->code;
        break;
    }
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *HYPERFOAM 数据行并保存泡沫超弹性参数。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量、温度依赖或数值无效返回相应错误码。
 * 数据顺序与旧程序一致：N=1 为 μ1,α1,ν1；N=2 为 μ1,α1,μ2,α2,ν1,ν2；
 * N=3 第一行为 μ1,α1,μ2,α2,μ3,α3,ν1,ν2，第二行为 ν3。
 * 当前实现不支持温度列，出现额外字段时明确报错。
 */
int parse_hyperfoam_data(CcxParserState *state, char *fields[], int count)
{
    double mu[3] = {0.0, 0.0, 0.0};
    double alpha[3] = {0.0, 0.0, 0.0};
    double nu[3] = {0.0, 0.0, 0.0};
    double value;
    int expected;
    int start;
    int i;
    int status;

    if (state->hyperfoam_order < 1 || state->hyperfoam_order > 3) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "内部 *HYPERFOAM 阶数无效");
        return state->error->code;
    }
    if (state->hyperfoam_order <= 2) {
        expected = 3 * state->hyperfoam_order;
        if (count > expected) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "当前实现不支持温度依赖的 *HYPERFOAM 数据或多余字段");
            return state->error->code;
        }
        if (count != expected) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERFOAM N=%d 需要 %d 个有限参数",
                          state->hyperfoam_order, expected);
            return state->error->code;
        }
        start = 0;
    } else if (state->hyperfoam_pending_count == 0) {
        if (count > 8) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "当前实现不支持温度依赖的 *HYPERFOAM 数据或多余字段");
            return state->error->code;
        }
        if (count != 8) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERFOAM N=3 第一行需要 8 个有限参数");
            return state->error->code;
        }
        start = 0;
    } else if (state->hyperfoam_pending_count == 8) {
        if (count > 1) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "当前实现不支持温度依赖的 *HYPERFOAM 数据或多余字段");
            return state->error->code;
        }
        if (count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERFOAM N=3 第二行需要 1 个有限参数 ν3");
            return state->error->code;
        }
        start = 8;
    } else {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "内部 *HYPERFOAM 跨行状态无效");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (!ccx_parse_double(fields[i], &value)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERFOAM 参数必须为有限数");
            return state->error->code;
        }
        state->hyperfoam_pending[start + i] = value;
    }
    state->hyperfoam_pending_count = start + count;
    if (state->hyperfoam_pending_count != state->hyperfoam_required) {
        return CCX_OK;
    }
    for (i = 0; i < state->hyperfoam_order; ++i) {
        mu[i] = state->hyperfoam_pending[2 * i];
        alpha[i] = state->hyperfoam_pending[2 * i + 1];
        nu[i] = state->hyperfoam_pending[2 * state->hyperfoam_order + i];
    }
    status = ccx_model_set_hyperfoam(
        state->model, state->active_material, state->hyperfoam_order,
        mu, alpha, nu, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *DENSITY 的一行数据：单字段为常值密度，两字段为密度和温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 同一 *DENSITY 块只能全部使用单字段或全部使用温度相关两字段；
 * 常值仅允许一行，温度相关数据点的温度必须严格递增。
 */
int parse_density_data(CcxParserState *state, char *fields[], int count)
{
    double density;
    double temperature = 0.0;
    int temperature_row;
    int status;

    if (count != 1 && count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 需要密度或密度加温度数据");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &density)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 需要有限密度值");
        return state->error->code;
    }
    temperature_row = (count == 2);
    if (temperature_row &&
        !ccx_parse_double(fields[1], &temperature)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 温度必须为有限数");
        return state->error->code;
    }
    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 前缺少 *MATERIAL");
        return state->error->code;
    }
    if (temperature_row) {
        status = ccx_model_add_density_point(
            state->model, state->active_material, density, temperature,
            state->error);
    } else {
        if (state->block_data_count > 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DENSITY 常值数据只能有一行");
            return state->error->code;
        }
        status = ccx_model_set_density(
            state->model, state->active_material, density, state->error);
    }
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *EXPANSION 的一行数据：按关键字 TYPE 读取 1/3/6 个热膨胀系数，
 * 末尾可带温度列形成温度相关数据点。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * ISO 常值 1 字段、温度点 2 字段；ORTHO 常值 3 字段、温度点 4 字段；
 * ANISO 常值 6 字段、温度点 7 字段。同一 *EXPANSION 块内不能混用常值行
 * 和温度相关行，也不能混用不同的 TYPE；温度数据点由模型接口校验严格递增
 * 和 ZERO 一致性。
 */
int parse_expansion_data(CcxParserState *state, char *fields[], int count)
{
    const CcxMaterial *material;
    double coefficients[6];
    double temperature = 0.0;
    int expansion_type = state->expansion_type;
    int coefficient_count;
    int temperature_row;
    int i;
    int status;

    if (expansion_type == CCX_EXPANSION_ORTHOTROPIC) {
        coefficient_count = 3;
    } else if (expansion_type == CCX_EXPANSION_ANISOTROPIC) {
        coefficient_count = 6;
    } else {
        coefficient_count = 1;
    }
    if (count == coefficient_count) {
        temperature_row = 0;
    } else if (count == coefficient_count + 1) {
        temperature_row = 1;
    } else {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION,TYPE=%s 需要 %d 个系数或 %d 个系数加温度",
                      expansion_type == CCX_EXPANSION_ORTHOTROPIC
                          ? "ORTHO"
                          : (expansion_type == CCX_EXPANSION_ANISOTROPIC
                                 ? "ANISO"
                                 : "ISO"),
                      coefficient_count, coefficient_count);
        return state->error->code;
    }
    memset(coefficients, 0, sizeof(coefficients));
    for (i = 0; i < coefficient_count; ++i) {
        if (!ccx_parse_double(fields[i], &coefficients[i])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EXPANSION 参数必须为有限数");
            return state->error->code;
        }
    }
    if (temperature_row &&
        !ccx_parse_double(fields[coefficient_count], &temperature)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 参数必须为有限数");
        return state->error->code;
    }
    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 前缺少 *MATERIAL");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (state->block_data_count == 0 && material->expansion_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
            "材料热膨胀重复定义：%s", material->name);
        return state->error->code;
    }
    if (temperature_row) {
        if (material->expansion_defined &&
            !material->expansion_temperature_dependent) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料不能混合常值和温度相关热膨胀数据：%s",
                          material->name);
            return state->error->code;
        }
        if (material->expansion_defined &&
            material->expansion_type != expansion_type) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料不能混用不同类型的热膨胀系数：%s",
                          material->name);
            return state->error->code;
        }
        status = ccx_model_add_expansion_point_vector(
            state->model, state->active_material, expansion_type,
            coefficients, temperature, state->expansion_zero,
            state->error);
    } else {
        if (material->expansion_temperature_dependent) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料不能混合常值和温度相关热膨胀数据：%s",
                          material->name);
            return state->error->code;
        }
        if (state->block_data_count > 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EXPANSION 常值数据只能有一行");
            return state->error->code;
        }
        status = ccx_model_set_expansion_vector(
            state->model, state->active_material, expansion_type,
            coefficients, state->expansion_zero, state->error);
    }
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *MATERIAL 关键字：创建材料并等待紧邻的 *ELASTIC。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_material(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME"};
    const char *name;
    ccx_int material_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MATERIAL 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    name = find_option(keyword, "NAME");
    if (name == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MATERIAL 缺少 NAME 选项");
        return state->error->code;
    }
    status = ccx_model_add_material(state->model, name, state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    material_index = ccx_model_find_material(state->model, name);
    state->active_material = material_index;
    begin_block(state, BLOCK_MATERIAL);
    return CCX_OK;
}

/*
 * 处理 *ELASTIC 关键字：校验它紧跟 *MATERIAL 并开始弹性常数数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_elastic(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE"};
    const char *type;
    const CcxMaterial *material;
    CcxElasticType elastic_type = CCX_ELASTIC_ISOTROPIC;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL) {
        if (ccx_names_equal(type, "ISO") ||
            ccx_names_equal(type, "ISOTROPIC")) {
            elastic_type = CCX_ELASTIC_ISOTROPIC;
        } else if (ccx_names_equal(type, "ANISOTROPIC") ||
                   ccx_names_equal(type, "ANISO")) {
            elastic_type = CCX_ELASTIC_ANISOTROPIC;
        } else if (ccx_names_equal(type, "ORTHO") ||
                   ccx_names_equal(type, "ORTHOTROPIC")) {
            elastic_type = CCX_ELASTIC_ORTHOTROPIC;
        } else if (ccx_names_equal(type, "ENGINEERING CONSTANTS") ||
                   ccx_names_equal(type, "ENGINEERINGCONSTANTS")) {
            elastic_type = CCX_ELASTIC_ENGINEERING;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "不支持的 *ELASTIC,TYPE 选项：%s", type);
            return state->error->code;
        }
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 必须紧跟在 *MATERIAL 之后");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->hyperelastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *ELASTIC 和 *HYPERELASTIC/*HYPERFOAM：%s",
                      material->name);
        return state->error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 必须定义在 *PLASTIC 之前：%s",
                      material->name);
        return state->error->code;
    }
    if (material->creep_defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "材料不能同时定义 *ELASTIC 与 *CREEP：%s",
                      material->name);
        return state->error->code;
    }
    state->elastic_type = (int)elastic_type;
    if (elastic_type == CCX_ELASTIC_ANISOTROPIC) {
        state->elastic_required = 21;
    } else if (elastic_type == CCX_ELASTIC_ORTHOTROPIC ||
               elastic_type == CCX_ELASTIC_ENGINEERING) {
        state->elastic_required = 9;
    } else {
        state->elastic_required = 0;
    }
    state->elastic_pending_count = 0;
    state->elastic_points_completed = 0;
    state->elastic_temperature_data = 0;
    memset(state->elastic_pending, 0, sizeof(state->elastic_pending));
    begin_block(state, BLOCK_ELASTIC);
    return CCX_OK;
}

/*
 * 处理 *PLASTIC 关键字：接受 ISOTROPIC、KINEMATIC 和 COMBINED 硬化。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或材料状态无效返回相应错误码。
 */
int handle_plastic(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"HARDENING"};
    const char *hardening;
    const CcxMaterial *material;
    int hardening_kind = CCX_PLASTIC_HARDENING_ISOTROPIC;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PLASTIC 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    hardening = find_option(keyword, "HARDENING");
    if (hardening != NULL) {
        if (ccx_names_equal(hardening, "ISOTROPIC")) {
            hardening_kind = CCX_PLASTIC_HARDENING_ISOTROPIC;
        } else if (ccx_names_equal(hardening, "KINEMATIC")) {
            hardening_kind = CCX_PLASTIC_HARDENING_KINEMATIC;
        } else if (ccx_names_equal(hardening, "COMBINED")) {
            hardening_kind = CCX_PLASTIC_HARDENING_COMBINED;
        } else if (input_compact_name_equal(hardening, "JOHNSON COOK")) {
            hardening_kind = CCX_PLASTIC_HARDENING_JOHNSON_COOK;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "不支持的 *PLASTIC,HARDENING 选项：%s", hardening);
            return state->error->code;
        }
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PLASTIC 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->mohr_coulomb_defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "材料不能同时定义 *PLASTIC 和 *MOHR COULOMB：%s",
                      material->name);
        return state->error->code;
    }
    if (material->hyperelastic_defined || material->hyperfoam_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *PLASTIC 和 *HYPERELASTIC/*HYPERFOAM：%s",
                      material->name);
        return state->error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PLASTIC 前必须定义 *ELASTIC：%s", material->name);
        return state->error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料塑性定义重复：%s", material->name);
        return state->error->code;
    }
    if (hardening_kind == CCX_PLASTIC_HARDENING_JOHNSON_COOK &&
        material->creep_defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "材料不能同时定义 Johnson-Cook *PLASTIC 和 *CREEP：%s",
                      material->name);
        return state->error->code;
    }
    if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
        material->creep_defined &&
        hardening_kind != CCX_PLASTIC_HARDENING_ISOTROPIC) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "各向异性/正交各向异性/工程常数线弹性与 *PLASTIC "
                      "非各向同性硬化和 *CREEP 组合不支持：%s",
                      material->name);
        return state->error->code;
    }
    status = ccx_model_set_plastic_hardening(state->model,
                                             state->active_material,
                                             hardening_kind, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    begin_block(state, BLOCK_PLASTIC);
    return CCX_OK;
}

/*
 * 处理 *RATE DEPENDENT 关键字：仅支持 TYPE=JOHNSON COOK 且必须位于同一材料
 * 已定义的 Johnson-Cook *PLASTIC 之后。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、类型、顺序或重复定义无效返回相应
 * 错误码。数据行由 parse_rate_dependent_data 读取。
 */
int handle_rate_dependent(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE"};
    const char *type;
    const CcxMaterial *material;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RATE DEPENDENT 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    type = find_option(keyword, "TYPE");
    if (type == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RATE DEPENDENT 缺少 TYPE=JOHNSON COOK");
        return state->error->code;
    }
    if (!input_compact_name_equal(type, "JOHNSON COOK")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "不支持的 *RATE DEPENDENT,TYPE 选项：%s"
                      "（仅支持 JOHNSON COOK）", type);
        return state->error->code;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RATE DEPENDENT 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RATE DEPENDENT 前缺少 *MATERIAL");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (!material->plastic_defined ||
        material->plastic_hardening != CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        if (material->plastic_defined) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*RATE DEPENDENT 仅支持 HARDENING=JOHNSON COOK 的 "
                          "*PLASTIC：%s", material->name);
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*RATE DEPENDENT 必须位于 HARDENING=JOHNSON COOK 的 "
                          "*PLASTIC 之后：%s", material->name);
        }
        return state->error->code;
    }
    if (material->johnson_cook_rate_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料 *RATE DEPENDENT 定义重复：%s", material->name);
        return state->error->code;
    }
    begin_block(state, BLOCK_RATE_DEPENDENT);
    return CCX_OK;
}

/*
 * 处理 *CREEP 关键字：支持 LAW=NORTON 的 Norton 时间硬化蠕变。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或材料状态无效返回相应错误码。
 * 接受各向同性及各向异性线弹性材料（后者与 *PLASTIC 仅允许各向同性硬化
 * 或纯蠕变组合），数据行在后续解析中读取。
 */
int handle_creep(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"LAW"};
    const char *law;
    const CcxMaterial *material;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CREEP 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    law = find_option(keyword, "LAW");
    if (law != NULL && !ccx_names_equal(law, "NORTON")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "不支持的 *CREEP,LAW 选项：%s（仅支持 NORTON）", law);
        return state->error->code;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CREEP 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->mohr_coulomb_defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "材料不能同时定义 *CREEP 和 *MOHR COULOMB：%s",
                      material->name);
        return state->error->code;
    }
    if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
        material->plastic_defined &&
        material->plastic_hardening != CCX_PLASTIC_HARDENING_ISOTROPIC) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "各向异性/正交各向异性/工程常数线弹性与 *PLASTIC "
                      "非各向同性硬化和 *CREEP 组合不支持：%s",
                      material->name);
        return state->error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "材料不能同时定义 *CREEP 和 *HYPERELASTIC/*HYPERFOAM：%s",
                      material->name);
        return state->error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CREEP 前必须定义 *ELASTIC：%s", material->name);
        return state->error->code;
    }
    if (material->plastic_defined) {
        if (material->plastic_hardening ==
            CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "材料不能同时定义 Johnson-Cook *PLASTIC 和 *CREEP：%s",
                          material->name);
            return state->error->code;
        }
    }
    if (material->creep_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料蠕变定义重复：%s", material->name);
        return state->error->code;
    }
    begin_block(state, BLOCK_CREEP);
    return CCX_OK;
}

/*
 * 处理 *MOHR COULOMB 关键字：定义 Mohr-Coulomb 内摩擦角与剪胀角。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、前置材料、重复定义、材料组合或
 * 温度相关数据无效返回相应错误码。
 */
int handle_mohr_coulomb(CcxParserState *state, const CcxKeyword *keyword)
{
    const CcxMaterial *material;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB 必须在 *MATERIAL 之后定义");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->mohr_coulomb_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料 *MOHR COULOMB 定义重复：%s", material->name);
        return state->error->code;
    }
    if (material->plastic_defined || material->creep_defined ||
        material->hyperelastic_defined || material->hyperfoam_defined ||
        material->johnson_cook_defined ||
        material->johnson_cook_rate_defined ||
        material->cyclic_point_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "材料不能同时定义 *MOHR COULOMB 与 其他材料非线性：%s",
                      material->name);
        return state->error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB 前必须定义 *ELASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (material->elastic_type != CCX_ELASTIC_ISOTROPIC) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MOHR COULOMB 仅支持各向同性线弹性：%s",
                      material->name);
        return state->error->code;
    }
    if (material->elastic_temperature_dependent ||
        material->expansion_temperature_dependent) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MOHR COULOMB 不支持温度相关弹性或膨胀数据：%s",
                      material->name);
        return state->error->code;
    }
    begin_block(state, BLOCK_MOHR_COULOMB);
    return CCX_OK;
}

/*
 * 处理 *MOHR COULOMB HARDENING 关键字：定义粘聚力-等效塑性应变曲线。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、前置 *MOHR COULOMB、重复定义或
 * 温度相关数据无效返回相应错误码。
 */
int handle_mohr_coulomb_hardening(CcxParserState *state,
                                  const CcxKeyword *keyword)
{
    const CcxMaterial *material;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB HARDENING 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB HARDENING 必须位于同一材料的属性"
                      "定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->mohr_hardening_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料 *MOHR COULOMB HARDENING 定义重复：%s",
                      material->name);
        return state->error->code;
    }
    if (!ccx_names_equal(state->last_keyword, "*MOHR COULOMB")) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB HARDENING 必须紧跟同一材料的 "
                      "*MOHR COULOMB");
        return state->error->code;
    }
    if (!material->mohr_coulomb_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MOHR COULOMB HARDENING 前必须定义 *MOHR COULOMB：%s",
                      material->name);
        return state->error->code;
    }
    begin_block(state, BLOCK_MOHR_COULOMB_HARDENING);
    return CCX_OK;
}

/*
 * 处理 *CYCLIC HARDENING 关键字：为混合硬化材料定义各向同性曲线。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或材料状态无效返回相应错误码。
 */
int handle_cyclic_hardening(CcxParserState *state,
                                   const CcxKeyword *keyword)
{
    const CcxMaterial *material;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (!material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 前必须定义 *PLASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (material->plastic_hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        if (material->plastic_hardening ==
            CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "Johnson-Cook *PLASTIC 不支持 *CYCLIC HARDENING：%s",
                          material->name);
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CYCLIC HARDENING 只能用于 HARDENING=COMBINED：%s",
                          material->name);
        }
        return state->error->code;
    }
    if (material->cyclic_point_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 定义重复：%s", material->name);
        return state->error->code;
    }
    begin_block(state, BLOCK_CYCLIC_HARDENING);
    return CCX_OK;
}

/*
 * 处理 *HYPERELASTIC 关键字：支持 NEO HOOKE、MOONEY-RIVLIN、YEOH、
 * ARRUDA-BOYCE、OGDEN（N=1 到 3）、POLYNOMIAL（N=1 到 3）和
 * REDUCED POLYNOMIAL（N=1 到 3）；一阶多项式保持既有等价映射。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、模型选项或材料状态无效返回相应错误码。
 */
int handle_hyperelastic(CcxParserState *state,
                               const CcxKeyword *keyword)
{
    const CcxMaterial *material;
    int model = 0;
    int order = 1;
    int order_given = 0;
    int required = 0;
    int coefficient_count;
    int i;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HYPERELASTIC 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HYPERELASTIC 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (material->hyperfoam_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *HYPERFOAM 与 *HYPERELASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料超弹性定义重复：%s", material->name);
        return state->error->code;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];
        const char *value = keyword->option_value[i];
        const char *model_text = NULL;
        int selected = 0;

        if (value[0] != '\0') {
            if (ccx_names_equal(name, "MODEL")) {
                model_text = value;
            } else if (ccx_names_equal(name, "N")) {
                ccx_int parsed_order;
                if (!ccx_parse_int64(value, &parsed_order) ||
                    parsed_order < 1 || parsed_order > 3) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "*HYPERELASTIC 的 N 必须为 1 到 3 的整数");
                    return state->error->code;
                }
                order = (int)parsed_order;
                order_given = 1;
                continue;
            } else {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "不支持 *HYPERELASTIC 选项 %s=%s", name, value);
                return state->error->code;
            }
        } else {
            model_text = name;
        }
        if (ccx_names_equal(model_text, "NEO HOOKE")) {
            selected = 1;
        } else if (ccx_names_equal(model_text, "MOONEY-RIVLIN")) {
            selected = 2;
        } else if (ccx_names_equal(model_text, "YEOH")) {
            selected = 3;
        } else if (ccx_names_equal(model_text, "ARRUDA-BOYCE")) {
            selected = 4;
        } else if (ccx_names_equal(model_text, "OGDEN")) {
            selected = 5;
        } else if (ccx_names_equal(model_text, "POLYNOMIAL")) {
            selected = 6;
        } else if (ccx_names_equal(model_text, "REDUCED POLYNOMIAL")) {
            selected = 7;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "不支持 *HYPERELASTIC 模型：%s", model_text);
            return state->error->code;
        }
        if (model != 0 && model != selected) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERELASTIC 模型选项重复或冲突");
            return state->error->code;
        }
        model = selected;
    }
    if (model == 0) {
        model = 6;
    }
    if (model == 6 || model == 7) {
        if (order == 1) {
            if (model == 6) {
                model = 2;
            } else {
                model = 1;
            }
        }
    } else if (model == 5) {
        if (order < 1 || order > 3) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERELASTIC,OGDEN 的 N 必须为 1 到 3 的整数");
            return state->error->code;
        }
    } else if (order_given) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "只有 OGDEN、POLYNOMIAL 或 REDUCED POLYNOMIAL 接受 N 选项");
        return state->error->code;
    }
    switch (model) {
    case 1:
        required = 2;
        break;
    case 2:
    case 4:
        required = 3;
        break;
    case 3:
        required = 6;
        break;
    case 5:
        required = 3 * order;
        break;
    case 6:
        coefficient_count = (order == 2) ? 5 : 9;
        required = coefficient_count + order;
        break;
    case 7:
        required = 2 * order;
        break;
    default:
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "超弹性模型编号无效");
        return state->error->code;
    }
    if (required > 12) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "超弹性参数数量超出内部上限");
        return state->error->code;
    }
    state->hyperelastic_model = model;
    state->hyperelastic_order = order;
    state->hyperelastic_required = required;
    state->hyperelastic_pending_count = 0;
    memset(state->hyperelastic_pending, 0, sizeof(state->hyperelastic_pending));
    begin_block(state, BLOCK_HYPERELASTIC);
    return CCX_OK;
}

/*
 * 处理 *HYPERFOAM 关键字：接受可选 N=1/2/3，默认 N=1。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、材料状态或参数无效返回错误码。
 * *HYPERFOAM 必须位于 *STEP 之前且紧跟在当前材料属性块内，不能与
 * *HYPERELASTIC、*ELASTIC、*PLASTIC 或 *CREEP 组合，也不能重复定义。
 */
int handle_hyperfoam(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"N"};
    const char *order_text;
    const CcxMaterial *material;
    ccx_int parsed_order;
    int order = 1;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HYPERFOAM 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    order_text = find_option(keyword, "N");
    if (order_text != NULL) {
        if (!ccx_parse_int64(order_text, &parsed_order) ||
            parsed_order < 1 || parsed_order > 3) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERFOAM 的 N 必须为 1 到 3 的整数");
            return state->error->code;
        }
        order = (int)parsed_order;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HYPERFOAM 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->hyperfoam_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料泡沫超弹性定义重复：%s", material->name);
        return state->error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *HYPERFOAM 与 *HYPERELASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (material->elastic_defined || material->plastic_defined ||
        material->creep_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *HYPERFOAM 与 "
                      "*ELASTIC/*PLASTIC/*CREEP：%s",
                      material->name);
        return state->error->code;
    }
    state->hyperfoam_order = order;
    state->hyperfoam_required = 3 * order;
    state->hyperfoam_pending_count = 0;
    memset(state->hyperfoam_pending, 0, sizeof(state->hyperfoam_pending));
    begin_block(state, BLOCK_HYPERFOAM);
    return CCX_OK;
}

/*
 * 处理 *DENSITY 关键字：要求仍处于材料定义序列内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_density(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 必须紧跟 *MATERIAL 属性块");
        return state->error->code;
    }
    begin_block(state, BLOCK_DENSITY);
    return CCX_OK;
}

/*
 * 处理 *EXPANSION 关键字：支持 TYPE=ISO/ISOTROPIC、ORTHO/ORTHOTROPIC、
 * ANISO/ANISOTROPIC 和 ZERO 参考温度。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、类型或材料状态无效返回错误码。
 */
int handle_expansion(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE", "ZERO"};
    const char *type;
    const char *zero;
    double zero_value = 0.0;
    int expansion_type = CCX_EXPANSION_ISOTROPIC;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL) {
        if (ccx_names_equal(type, "ISO") ||
            ccx_names_equal(type, "ISOTROPIC")) {
            expansion_type = CCX_EXPANSION_ISOTROPIC;
        } else if (ccx_names_equal(type, "ORTHO") ||
                   ccx_names_equal(type, "ORTHOTROPIC")) {
            expansion_type = CCX_EXPANSION_ORTHOTROPIC;
        } else if (ccx_names_equal(type, "ANISO") ||
                   ccx_names_equal(type, "ANISOTROPIC")) {
            expansion_type = CCX_EXPANSION_ANISOTROPIC;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "不支持的 *EXPANSION,TYPE 选项：%s", type);
            return state->error->code;
        }
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 必须紧跟 *MATERIAL 属性块");
        return state->error->code;
    }
    zero = find_option(keyword, "ZERO");
    if (zero != NULL && !ccx_parse_double(zero, &zero_value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "ZERO 参考温度必须为有限数");
        return state->error->code;
    }
    state->expansion_zero = zero_value;
    state->expansion_type = expansion_type;
    begin_block(state, BLOCK_EXPANSION);
    return CCX_OK;
}

/*
 * 校验各向异性弹性、各向异性热膨胀与材料组合、分析类型和单元类别的限制。
 * model：模型；spec：分析请求；line：错误记录行号；error：错误对象。
 * 返回值：允许返回 CCX_OK；各向异性弹性与接触/绑定组合、ORTHO/ANISO
 * 热膨胀与接触/绑定、塑性/循环硬化/蠕变/超弹性组合、NLGEOM、非实体非壳
 * 单元或二维实体面外剪系数非零时返回 CCX_ERR_UNSUPPORTED。
 */
int input_validate_anisotropic_rules(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     size_t line, CcxError *error)
{
    size_t i;
    int has_contact_or_tie =
        (model->contact_pair_count > 0 || model->tie_count > 0) ? 1 : 0;

    if (model == NULL || spec == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, line, "各向异性规则校验输入为空");
        return error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];
        if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
            has_contact_or_tie) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                          "各向异性/正交各向异性/工程常数线弹性暂不支持接触或绑定：%s",
                          material->name);
            return error->code;
        }
        if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
            material->creep_defined) {
            if (material->plastic_defined &&
                material->plastic_hardening !=
                    CCX_PLASTIC_HARDENING_ISOTROPIC) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                              "各向异性/正交各向异性/工程常数线弹性与 "
                              "*PLASTIC 非各向同性硬化和 *CREEP 组合不支持：%s",
                              material->name);
                return error->code;
            }
            if (spec->nlgeom) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                              "各向异性/正交各向异性/工程常数线弹性与 "
                              "*CREEP 组合仅支持小应变静力，不支持 NLGEOM：%s",
                              material->name);
                return error->code;
            }
        }
        if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
            material->plastic_defined) {
            if (material->plastic_hardening ==
                CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                              "各向异性/正交各向异性/工程常数线弹性不支持 "
                              "Johnson-Cook *PLASTIC：%s", material->name);
                return error->code;
            }
            if (spec->nlgeom) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                              "各向异性/正交各向异性/工程常数线弹性与 "
                              "*PLASTIC 组合仅支持小应变静力，不支持 NLGEOM：%s",
                              material->name);
                return error->code;
            }
        }
        if (material->expansion_defined &&
            material->expansion_type != CCX_EXPANSION_ISOTROPIC) {
            if (has_contact_or_tie) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                              "各向异性热膨胀不支持接触或绑定：%s",
                              material->name);
                return error->code;
            }
            if (material->plastic_defined || material->creep_defined ||
                material->hyperelastic_defined ||
                material->hyperfoam_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                              "各向异性热膨胀不支持与塑性、循环硬化、蠕变或"
                              "超弹性组合：%s",
                              material->name);
                return error->code;
            }
            if (spec->nlgeom) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                              "各向异性热膨胀仅支持线性静力，不支持 NLGEOM：%s",
                              material->name);
                return error->code;
            }
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        const CcxSection *section;
        const CcxMaterial *material;

        if (info == NULL || info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT ||
            info->category == CCX_CATEGORY_MASS ||
            info->category == CCX_CATEGORY_DCOUP) {
            continue;
        }
        if (element->section_index < 0 ||
            element->section_index >= model->section_count) {
            continue;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            section->material_index >= model->material_count) {
            continue;
        }
        material = &model->materials[section->material_index];
        if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
            info->category != CCX_CATEGORY_SOLID &&
            info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                          "各向异性/正交各向异性/工程常数线弹性只支持实体单元和壳单元：%"
                          PRId64,
                          element->id);
            return error->code;
        }
        if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
            material->plastic_defined &&
            !(info->category == CCX_CATEGORY_SOLID &&
              info->dimension == 3)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                          "各向异性/正交各向异性/工程常数线弹性与 *PLASTIC "
                          "组合仅支持三维实体小应变静力：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
            material->creep_defined &&
            !(info->category == CCX_CATEGORY_SOLID &&
              info->dimension == 3)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                          "各向异性/正交各向异性/工程常数线弹性与 *CREEP "
                          "组合仅支持三维实体小应变静力：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material->expansion_defined &&
            material->expansion_type != CCX_EXPANSION_ISOTROPIC &&
            info->category != CCX_CATEGORY_SOLID &&
            info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                          "各向异性热膨胀只支持实体单元和壳单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material->expansion_defined &&
            material->expansion_type == CCX_EXPANSION_ANISOTROPIC &&
            info->category == CCX_CATEGORY_SOLID &&
            info->dimension == 2 &&
            ccx_material_expansion_has_out_of_plane_shear(material)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, line,
                          "二维实体不支持 αxz/αyz 非零的各向异性热膨胀：%"
                          PRId64,
                          element->id);
            return error->code;
        }
    }
    return CCX_OK;
}
