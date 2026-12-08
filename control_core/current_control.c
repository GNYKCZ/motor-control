/** 阅读定位：电流控制纯算法：输入A、V、rad、s和调用者独占积分，输出dq测量、受限电压与UVW占空比。通用double入口作为数值对照；bounded与phase14共用校验和PI/SVPWM公式，phase14用Flash三角表。成功才同时提交状态与输出；不负责外设或使能。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** 位置式PI与最终联合限幅反馈；按M2b契约独立实现，不复制例程PID/USER CODE。
 * 除调用者的两个积分外无持久状态；M2a直接复用，无第二套变换/调制算法。 */
#include "current_control.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

#if defined(__FAST_MATH__)
#error "current_control requires finite-input checks; do not enable fast-math"
#endif

/** 检查单轴显式增益，不对合法增益自动整定或补默认值。 */
static bool current_control_axis_is_valid(current_control_axis_t axis)
{
    return isfinite(axis.kp_V_per_A) && axis.kp_V_per_A >= 0.0f
        && isfinite(axis.ki_V_per_A_s) && axis.ki_V_per_A_s >= 0.0f
        && isfinite(axis.tracking_gain_per_s) && axis.tracking_gain_per_s >= 0.0f;
}

/** 公开状态/请求必须能表示为有限float；不把溢出静默裁成另一个控制器。 */
static bool current_control_fits_float(double value)
{
    return isfinite(value) && fabs(value) <= FLT_MAX;
}

bool current_control_init(current_control_state_t *state)
{
    return current_control_reset(state);
}

bool current_control_reset(current_control_state_t *state)
{
    if (state == NULL) {
        return false;
    }
    *state = (current_control_state_t){0};
    return true;
}

bool current_control_step(current_control_state_t *state, current_control_config_t config,
    current_control_input_t input, current_control_output_t *output)
{
    if (output == NULL) {
        return false;
    }
    *output = (current_control_output_t){0};
    if (state == NULL || !current_control_axis_is_valid(config.d) || !current_control_axis_is_valid(config.q)
        || !isfinite(config.reference_limit_A) || config.reference_limit_A <= 0.0f
        || !isfinite(config.modulation_limit) || config.modulation_limit <= 0.0f || config.modulation_limit > 1.0f
        || !isfinite(config.minimum_dt_s) || config.minimum_dt_s <= 0.0f
        || !isfinite(config.maximum_dt_s) || config.maximum_dt_s < config.minimum_dt_s
        || !isfinite(input.reference_d_A) || !isfinite(input.reference_q_A)
        || !isfinite(input.dt_s) || input.dt_s < config.minimum_dt_s || input.dt_s > config.maximum_dt_s
        || !isfinite(state->integral_d_V) || !isfinite(state->integral_q_V)) {
        return false;
    }
    current_control_output_t calculated = {0};
    if (!foc_transform_current(input.current_u_A, input.current_v_A,
            input.electrical_angle_rad, &calculated.measured)) {
        return false;
    }
    calculated.limited_reference_d_A = fminf(config.reference_limit_A,
        fmaxf(-config.reference_limit_A, input.reference_d_A));
    calculated.limited_reference_q_A = fminf(config.reference_limit_A,
        fmaxf(-config.reference_limit_A, input.reference_q_A));
    calculated.is_reference_limited = calculated.limited_reference_d_A != input.reference_d_A
        || calculated.limited_reference_q_A != input.reference_q_A;
    double error_d_A = (double)calculated.limited_reference_d_A - calculated.measured.current_d_A;
    double error_q_A = (double)calculated.limited_reference_q_A - calculated.measured.current_q_A;
    double requested_d_V = (double)config.d.kp_V_per_A * error_d_A + state->integral_d_V;
    double requested_q_V = (double)config.q.kp_V_per_A * error_q_A + state->integral_q_V;
    if (!current_control_fits_float(requested_d_V) || !current_control_fits_float(requested_q_V)) {
        return false;
    }
    calculated.requested_voltage_d_V = (float)requested_d_V;
    calculated.requested_voltage_q_V = (float)requested_q_V;
    if (!foc_modulate_voltage(calculated.requested_voltage_d_V, calculated.requested_voltage_q_V,
            input.electrical_angle_rad, input.bus_voltage_V, config.modulation_limit, &calculated.modulation)) {
        return false;
    }
    /* 使用实际传给调制器的float请求及它发布的最终受限float电压。
     * 两轴先算到临时量；即使只有q轴溢出，也绝不能提前提交d轴。 */
    double next_d_V = state->integral_d_V + (double)config.d.ki_V_per_A_s * input.dt_s * error_d_A
        + (double)config.d.tracking_gain_per_s * input.dt_s
            * ((double)calculated.modulation.limited_voltage_d_V - calculated.requested_voltage_d_V);
    double next_q_V = state->integral_q_V + (double)config.q.ki_V_per_A_s * input.dt_s * error_q_A
        + (double)config.q.tracking_gain_per_s * input.dt_s
            * ((double)calculated.modulation.limited_voltage_q_V - calculated.requested_voltage_q_V);
    if (!current_control_fits_float(next_d_V) || !current_control_fits_float(next_q_V)) {
        return false;
    }
    current_control_state_t next_state = {(float)next_d_V, (float)next_q_V};
    calculated.is_valid = true;
    *state = next_state;
    *output = calculated;
    return true;
}


/** 有界板级实验的单精度等价实现；保留通用double入口作为独立数值对照。
 * 共享一次sin/cos，未超圆界时不求根；所有参数受限，避免以优化为名删除非法输入门槛。 */
static bool cc_in_range(float value,float low,float high) { return value>=low && value<=high; }
static float cc_clip(float value,float limit) { return value>limit ? limit : (value< -limit ? -limit : value); }
/* sin(i*pi/512), i=0..256；常量在Flash。14bit相位每16count线性插值。
 * 单段线性插值理论绝对误差<=h²/8≈4.71e-6，另有float舍入；不改PI/SVPWM方程。 */
static const float cc_quarter[257]={
    0.0f,0.006135884649f,0.01227153829f,0.01840672991f,0.02454122852f,0.03067480318f,0.03680722294f,0.04293825693f,
    0.04906767433f,0.05519524435f,0.0613207363f,0.06744391956f,0.0735645636f,0.07968243797f,0.08579731234f,0.0919089565f,
    0.09801714033f,0.1041216339f,0.1102222073f,0.1163186309f,0.1224106752f,0.1284981108f,0.1345807085f,0.1406582393f,
    0.1467304745f,0.1527971853f,0.1588581433f,0.1649131205f,0.1709618888f,0.1770042204f,0.183039888f,0.1890686641f,
    0.195090322f,0.2011046348f,0.2071113762f,0.2131103199f,0.2191012402f,0.2250839114f,0.2310581083f,0.237023606f,
    0.2429801799f,0.2489276057f,0.2548656596f,0.2607941179f,0.2667127575f,0.2726213554f,0.2785196894f,0.2844075372f,
    0.2902846773f,0.2961508882f,0.3020059493f,0.30784964f,0.3136817404f,0.3195020308f,0.3253102922f,0.3311063058f,
    0.3368898534f,0.3426607173f,0.3484186802f,0.3541635254f,0.3598950365f,0.3656129978f,0.371317194f,0.3770074102f,
    0.3826834324f,0.3883450467f,0.3939920401f,0.3996241998f,0.405241314f,0.4108431711f,0.4164295601f,0.4220002708f,
    0.4275550934f,0.4330938189f,0.4386162385f,0.4441221446f,0.4496113297f,0.4550835871f,0.460538711f,0.4659764958f,
    0.4713967368f,0.4767992301f,0.4821837721f,0.4875501601f,0.4928981922f,0.498227667f,0.5035383837f,0.5088301425f,
    0.5141027442f,0.5193559902f,0.5245896827f,0.5298036247f,0.5349976199f,0.5401714727f,0.5453249884f,0.5504579729f,
    0.555570233f,0.5606615762f,0.5657318108f,0.5707807459f,0.5758081914f,0.5808139581f,0.5857978575f,0.5907597019f,
    0.5956993045f,0.6006164794f,0.6055110414f,0.6103828063f,0.6152315906f,0.6200572118f,0.6248594881f,0.6296382389f,
    0.6343932842f,0.6391244449f,0.6438315429f,0.648514401f,0.653172843f,0.6578066933f,0.6624157776f,0.6669999223f,
    0.6715589548f,0.6760927036f,0.6806009978f,0.6850836678f,0.6895405447f,0.6939714609f,0.6983762494f,0.7027547445f,
    0.7071067812f,0.7114321957f,0.7157308253f,0.720002508f,0.724247083f,0.7284643904f,0.7326542717f,0.7368165689f,
    0.7409511254f,0.7450577854f,0.7491363945f,0.753186799f,0.7572088465f,0.7612023855f,0.7651672656f,0.7691033376f,
    0.7730104534f,0.7768884657f,0.7807372286f,0.7845565972f,0.7883464276f,0.7921065773f,0.7958369046f,0.7995372691f,
    0.8032075315f,0.8068475535f,0.8104571983f,0.8140363297f,0.8175848132f,0.821102515f,0.8245893028f,0.8280450453f,
    0.8314696123f,0.834862875f,0.8382247056f,0.8415549774f,0.8448535652f,0.8481203448f,0.8513551931f,0.8545579884f,
    0.85772861f,0.8608669386f,0.8639728561f,0.8670462455f,0.8700869911f,0.8730949784f,0.8760700942f,0.8790122264f,
    0.8819212643f,0.8847970984f,0.8876396204f,0.8904487232f,0.8932243012f,0.8959662498f,0.8986744657f,0.901348847f,
    0.9039892931f,0.9065957045f,0.9091679831f,0.911706032f,0.9142097557f,0.9166790599f,0.9191138517f,0.9215140393f,
    0.9238795325f,0.9262102421f,0.9285060805f,0.9307669611f,0.9329927988f,0.9351835099f,0.9373390119f,0.9394592236f,
    0.9415440652f,0.9435934582f,0.9456073254f,0.947585591f,0.9495281806f,0.951435021f,0.9533060404f,0.9551411683f,
    0.9569403357f,0.9587034749f,0.9604305194f,0.9621214043f,0.9637760658f,0.9653944417f,0.966976471f,0.9685220943f,
    0.9700312532f,0.971503891f,0.9729399522f,0.9743393828f,0.97570213f,0.9770281427f,0.9783173707f,0.9795697657f,
    0.9807852804f,0.9819638691f,0.9831054874f,0.9842100924f,0.9852776424f,0.9863080972f,0.9873014182f,0.9882575677f,
    0.98917651f,0.9900582103f,0.9909026354f,0.9917097537f,0.9924795346f,0.9932119492f,0.99390697f,0.9945645707f,
    0.9951847267f,0.9957674145f,0.9963126122f,0.9968202993f,0.9972904567f,0.9977230666f,0.9981181129f,0.9984755806f,
    0.9987954562f,0.9990777278f,0.9993223846f,0.9995294175f,0.9996988187f,0.9998305818f,0.9999247018f,0.9999811753f,
    1.0f,
};
static float cc_sine(unsigned phase)
{
    unsigned quadrant=phase>>12,pos=phase&4095u;
    if(quadrant&1u)pos=4096u-pos;
    unsigned index=pos>>4,remain=pos&15u;
    float v=cc_quarter[index];
    if(remain)v+=(cc_quarter[index+1u]-v)*((float)remain*0.0625f);
    return quadrant>=2u ? -v : v;
}
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 3
static const float cc_integral_max_V = 6.0f;
#else
static const float cc_integral_max_V = 2.0f;
#endif

static bool cc_bounded_valid(current_control_state_t *state,current_control_config_t c,
    current_control_input_t x,current_control_output_t *output)
{
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 3
    const float reference_max_A = 0.8f, modulation_max = 0.722f, sample_max_A = 1.3f;
#elif defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 2
    const float reference_max_A = 0.25f, modulation_max = 0.26f, sample_max_A = 0.45f;
#elif defined(BOARD_DQ_REFERENCE_MA) && BOARD_DQ_REFERENCE_MA == 60
    const float reference_max_A = 0.06f, modulation_max = 0.1f, sample_max_A = 0.2f;
#else
    const float reference_max_A = 0.05f, modulation_max = 0.1f, sample_max_A = 0.2f;
#endif
    if (output==NULL) { return false; }
    *output=(current_control_output_t){0};
    if (state==NULL || !cc_in_range(c.d.kp_V_per_A,0.0f,2.0f) || !cc_in_range(c.q.kp_V_per_A,0.0f,2.0f)
        || !cc_in_range(c.d.ki_V_per_A_s,0.0f,500.0f) || !cc_in_range(c.q.ki_V_per_A_s,0.0f,500.0f)
        || !cc_in_range(c.d.tracking_gain_per_s,0.0f,1000.0f) || !cc_in_range(c.q.tracking_gain_per_s,0.0f,1000.0f)
        || !cc_in_range(c.reference_limit_A,0.001f,reference_max_A) || !cc_in_range(c.modulation_limit,0.001f,modulation_max)
        || !cc_in_range(c.minimum_dt_s,0.0001f,0.002f) || !cc_in_range(c.maximum_dt_s,c.minimum_dt_s,0.002f)
        || !cc_in_range(x.dt_s,c.minimum_dt_s,c.maximum_dt_s) || !cc_in_range(x.bus_voltage_V,9.0f,15.0f)
        || !cc_in_range(x.current_u_A,-sample_max_A,sample_max_A) || !cc_in_range(x.current_v_A,-sample_max_A,sample_max_A)
        || !cc_in_range(x.electrical_angle_rad,0.0f,6.2831853072f)
        || !cc_in_range(x.reference_d_A,-1.0f,1.0f) || !cc_in_range(x.reference_q_A,-1.0f,1.0f)
        || !cc_in_range(state->integral_d_V,-cc_integral_max_V,cc_integral_max_V)
        || !cc_in_range(state->integral_q_V,-cc_integral_max_V,cc_integral_max_V)) { return false; }
    return true;
}
/** 共享单精度方程：测量投影→参考裁剪→比例+旧积分→dq联合圆限幅→三相中点注入→积分更新。积分含最终限幅电压的跟踪反馈，临时next全部合法才发布；板层仍需等UEV才采纳。 */
static bool cc_bounded_step(current_control_state_t *state,current_control_config_t c,
    current_control_input_t x,current_control_output_t *output,float sn,float cs)
{
    current_control_output_t y={0};
    float beta=(x.current_u_A+2.0f*x.current_v_A)*0.5773502692f;
    y.measured.current_d_A=x.current_u_A*cs+beta*sn;
    y.measured.current_q_A=-x.current_u_A*sn+beta*cs;y.measured.is_valid=true;
    y.limited_reference_d_A=cc_clip(x.reference_d_A,c.reference_limit_A);
    y.limited_reference_q_A=cc_clip(x.reference_q_A,c.reference_limit_A);
    y.is_reference_limited=y.limited_reference_d_A!=x.reference_d_A || y.limited_reference_q_A!=x.reference_q_A;
    float ed=y.limited_reference_d_A-y.measured.current_d_A,eq=y.limited_reference_q_A-y.measured.current_q_A;
    float vd=c.d.kp_V_per_A*ed+state->integral_d_V,vq=c.q.kp_V_per_A*eq+state->integral_q_V;
    y.requested_voltage_d_V=vd;y.requested_voltage_q_V=vq;
    float limit=c.modulation_limit*x.bus_voltage_V*0.5773502692f;
    float squared=vd*vd+vq*vq;
    y.modulation.is_voltage_limited=squared>limit*limit;
    if (y.modulation.is_voltage_limited) { float scale=limit/sqrtf(squared);vd*=scale;vq*=scale; }
    y.modulation.limited_voltage_d_V=vd;y.modulation.limited_voltage_q_V=vq;
    float alpha_v=vd*cs-vq*sn,beta_v=vd*sn+vq*cs;
    float u=alpha_v,v=-0.5f*alpha_v+0.8660254038f*beta_v,w=-0.5f*alpha_v-0.8660254038f*beta_v;
    float high=u>v ? u : v;high=high>w ? high : w;
    float low=u<v ? u : v;low=low<w ? low : w;
    float common=0.5f*(high+low),inverse_bus=1.0f/x.bus_voltage_V;
    y.modulation.duty_u=0.5f+(u-common)*inverse_bus;
    y.modulation.duty_v=0.5f+(v-common)*inverse_bus;
    y.modulation.duty_w=0.5f+(w-common)*inverse_bus;
    current_control_state_t next={state->integral_d_V+c.d.ki_V_per_A_s*x.dt_s*ed
        +c.d.tracking_gain_per_s*x.dt_s*(vd-y.requested_voltage_d_V),
        state->integral_q_V+c.q.ki_V_per_A_s*x.dt_s*eq
        +c.q.tracking_gain_per_s*x.dt_s*(vq-y.requested_voltage_q_V)};
    if (!cc_in_range(next.integral_d_V,-cc_integral_max_V,cc_integral_max_V)
        || !cc_in_range(next.integral_q_V,-cc_integral_max_V,cc_integral_max_V)
        || !cc_in_range(y.modulation.duty_u,0.0f,1.0f) || !cc_in_range(y.modulation.duty_v,0.0f,1.0f)
        || !cc_in_range(y.modulation.duty_w,0.0f,1.0f)) { return false; }
    y.modulation.is_valid=true;y.is_valid=true;*state=next;*output=y;return true;
}

bool current_control_step_bounded(current_control_state_t *state,current_control_config_t c,
    current_control_input_t x,current_control_output_t *output)
{
    if(!cc_bounded_valid(state,c,x,output))return false;
    return cc_bounded_step(state,c,x,output,sinf(x.electrical_angle_rad),cosf(x.electrical_angle_rad));
}

bool current_control_step_phase14(current_control_state_t *state,current_control_config_t c,
    current_control_input_t x,unsigned phase,current_control_output_t *output)
{
    if(phase>16383u){if(output)*output=(current_control_output_t){0};return false;}
    if(!cc_bounded_valid(state,c,x,output))return false;
    return cc_bounded_step(state,c,x,output,cc_sine(phase),cc_sine((phase+4096u)&16383u));
}
