/** 阅读定位：REF电流环桥接：REF模式由PendSV独占PI，ADC只交单槽包；共享邮箱/代次/提交用保存恢复PRIMASK的短临界区，数学运算不持锁。main只导出停机记录。历史normal/diag路径由编译宏隔离，不能把其启动benchmark说明套到默认REF。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** 当前闭环实验仅使用明确候选p7/d+1/z，非已验证标定。 */
#include "serial_frame.h"
#include "current_loop.h"
#include "current_control.h"
#include "board_io.h"
#include "board_config.h"
#include "motor_runtime.h"
#include "diag_trace.h"
#include "ref_shadow.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#if BOARD_DQ_CURRENT_LOOP
#if BOARD_CURRENT_FRF_HZ
/* 一个 20 Hz 周期的 1 kHz 样点，单位 µA。倍频用整数步长，闭环内不调用三角函数。 */
static const int16_t frf_sine_uA[50] = {
    0,1003,1990,2945,3854,4702,5476,6164,6755,7239,
    7608,7858,7984,7984,7858,7608,7239,6755,6164,5476,
    4702,3854,2945,1990,1003,0,-1003,-1990,-2945,-3854,
    -4702,-5476,-6164,-6755,-7239,-7608,-7858,-7984,-7984,-7858,
    -7608,-7239,-6755,-6164,-5476,-4702,-3854,-2945,-1990,-1003
};
#endif
#if BOARD_JOINT_COGGING
/* 同幅低速双向扫角。两端用相同占比的加减速，使三段的巡航速度幅值均为 0.08 rad/s。 */
static joint_reference_t cogging_leg(uint32_t elapsed_us, float from, float direction, float duration_s)
{
    const float t = elapsed_us * 0.000001f;
    const float ramp = 0.1f * duration_s;
    const float v = direction * 0.08f;
    if (t < ramp) {
        return (joint_reference_t){from + 0.5f * v * t * t / ramp, v * t / ramp};
    }
    if (t >= duration_s - ramp) {
        const float remaining = duration_s - t;
        return (joint_reference_t){from + v * (duration_s - ramp - 0.5f * remaining * remaining / ramp),
                                   v * remaining / ramp};
    }
    return (joint_reference_t){from + v * (t - 0.5f * ramp), v};
}

static joint_reference_t cogging_reference(uint32_t elapsed_us)
{
    if (elapsed_us < 500000u) { return cogging_leg(elapsed_us, 0.0f, 1.0f, 0.5f); }
    if (elapsed_us < 1500000u) { return cogging_leg(elapsed_us - 500000u, 0.036f, -1.0f, 1.0f); }
    if (elapsed_us < JOINT_ACTION_US) { return cogging_leg(elapsed_us - 1500000u, -0.036f, 1.0f, 0.5f); }
    return (joint_reference_t){0.0f, 0.0f};
}

#endif
#if BOARD_JOINT_COGGING == 2
#include "joint_cogging_table.h"
static const int16_t cogging_map_uA[JOINT_COGGING_POINTS] = JOINT_COGGING_TABLE_UA;
_Static_assert(JOINT_COGGING_START < 16384u && JOINT_COGGING_STEP == 16u &&
    JOINT_COGGING_POINTS >= 5u && JOINT_COGGING_POINTS <= 33u, "Invalid cogging map geometry");

static int16_t cogging_next_uA(uint16_t raw, int16_t previous)
{
    const unsigned offset = ((unsigned)raw + 16384u - JOINT_COGGING_START) & 16383u;
    const unsigned node = offset / JOINT_COGGING_STEP;
    int32_t target = 0;
    if (node < JOINT_COGGING_POINTS - 1u) {
        const int32_t fraction = (int32_t)(offset % JOINT_COGGING_STEP);
        target = cogging_map_uA[node] +
            ((int32_t)cogging_map_uA[node + 1u] - cogging_map_uA[node]) * fraction / (int32_t)JOINT_COGGING_STEP;
    } else if (offset == (JOINT_COGGING_POINTS - 1u) * JOINT_COGGING_STEP) {
        target = cogging_map_uA[node];
    }
    if (target > 3000) { target = 3000; }
    if (target < -3000) { target = -3000; }
    if (target > previous + 1000) { target = previous + 1000; }
    if (target < previous - 1000) { target = previous - 1000; }
    return (int16_t)target;
}
#endif
#if BOARD_JOINT_MODE
#define TRACE_COUNT (JOINT_ACTION_US / JOINT_PERIOD_US + 4u)
#define JOINT_DIVIDER (JOINT_PERIOD_US / 1000u)
#define JOINT_REFERENCE_UA_PER_COUNT (JOINT_PI_CURRENT_TEST == 3 ? 25 : (JOINT_PI_CURRENT_TEST == 2 ? 8 : (1 << JOINT_PI_CURRENT_TEST)))
/* 按工况用 1/2/8/25 µA 每计数保存 q 指令。串口始终导出 µA。 */
typedef struct {
    uint32_t t, sequence, target_urad;
    int16_t position_count, iq_mA, reference_counts, pulse_uA, speed_mrad_s;
    int32_t disturbance_uA;
    uint16_t solve_us, compute, latency, flags;
#if BOARD_JOINT_COGGING
    uint16_t raw_angle;
    int16_t cogging_uA;
#endif
} loop_point_t;
static unsigned applied_count;
static uint32_t last_sample_us, last_sample_sequence;
#else
#define TRACE_COUNT 256u
/* 只保留一次250ms瞬态；导出后不返还PA12资格。 */
typedef struct { uint32_t t,sequence; int16_t id,iq,reference,vd,vq;
    uint16_t compute,latency,flags,angle;
#if BOARD_SPEED_LOOP
    int16_t speed_centi_rad_s;
#else
    uint16_t duty;
#endif
    uint16_t raw_u,raw_v;
#if BOARD_POSITION_LOOP
    int16_t position_count, speed_ref_mrad_s;
#endif
} loop_point_t;
#endif
static loop_point_t points[TRACE_COUNT],candidate_point;
static volatile unsigned used,benchmark_step;
static unsigned exported;
static volatile uint32_t generation;
static uint32_t maximum_compute,maximum_latency,action_start;
static sensor_offset_t offset;
/* 固定的实验候选，绑定原采样配置。机械零位来自31-17-27保持角7453。 */
static const struct {
    uint32_t source_sampling_profile;
    uint16_t zero_count;
    uint8_t pole_pairs;
    int8_t direction;
} calibration = {0x00030001u, 7453u, 7u, 1};
static motor_sample_t mailbox;
static current_loop_context_t mailbox_context;
static volatile bool queued,inflight,benchmark_failed;
static volatile bool header_pending,trip_pending;
static struct {uint32_t reason,sequence,t,detail;} device_failure;
static bool device_pending;
void current_loop_device_failure(unsigned reason,uint32_t sequence,uint32_t device_us,uint32_t detail)
{
    uint32_t mask=board_enter_critical();
    if(!device_failure.reason){device_failure.reason=reason;device_failure.sequence=sequence;
        device_failure.t=device_us;device_failure.detail=detail;device_pending=true;}
    board_leave_critical(mask);
}
static struct { uint32_t reason,sequence,t,u,v,angle;int32_t detail; } first_trip;
#if BOARD_SPEED_LOOP
typedef struct {
    float iq_ref_A, integral_A;
    uint32_t midpoint_us;
    int16_t speed_centi_rad_s;
    bool initialized;
#if BOARD_POSITION_LOOP
    int16_t speed_ref_mrad_s;
#endif
} speed_state_t;
static float limit_magnitude(float value, float limit)
{
    if (value > limit) { return limit; }
    if (value < -limit) { return -limit; }
    return value;
}

/* 每个新编码器差分更新一次，其他电流拍保持上一次 Iq。只用整段位于本次动作内的差分。 */
static void speed_step(speed_state_t *next, const current_loop_context_t *feedback, float ramp)
{
    uint32_t midpoint = feedback->speed_midpoint_us;
    if (feedback->speed_dt_us == 0u || (int32_t)(midpoint - feedback->speed_dt_us - feedback->started_us) < 0
        || (next->initialized && midpoint == next->midpoint_us)) {
        return;
    }
    float dt_s = (float)(next->initialized ? midpoint - next->midpoint_us : feedback->speed_dt_us) * 0.000001f;
    const float speed_limit_rad_s = BOARD_SPEED_TARGET_MRAD_S * 0.001f;
    float speed_ref_rad_s = speed_limit_rad_s;
#if BOARD_POSITION_LOOP
    /* 外环P：机械计数误差换算为rad，限幅后送至速度PI；位置和速度同拍更新。 */
    float position_error_rad = (float)(BOARD_POSITION_TARGET_COUNT - feedback->position_count) * 0.000383495197f;
    speed_ref_rad_s = limit_magnitude(BOARD_POSITION_KP_PER_S * position_error_rad, speed_limit_rad_s);
    next->speed_ref_mrad_s = (int16_t)(speed_ref_rad_s * ramp * 1000.0f);
#endif
    float error = speed_ref_rad_s * ramp - feedback->speed_rad_s;
    float proportional = BOARD_SPEED_KP_A_PER_RAD_S * error;
    float integral = limit_magnitude(next->integral_A + BOARD_SPEED_KI_A_PER_RAD * error * dt_s, BOARD_SPEED_IQ_LIMIT_A);
    float requested = proportional + integral;
    if ((requested <= BOARD_SPEED_IQ_LIMIT_A || error < 0.0f)
        && (requested >= -BOARD_SPEED_IQ_LIMIT_A || error > 0.0f)) {
        next->integral_A = integral;
    }
    next->iq_ref_A = limit_magnitude(proportional + next->integral_A, BOARD_SPEED_IQ_LIMIT_A);
    next->speed_centi_rad_s = (int16_t)(feedback->speed_rad_s * 100.0f);
    next->midpoint_us = midpoint;
    next->initialized = true;
}
#endif

/* 电流与外环使用同一个待提交状态，下一次 UEV 确认后整体生效。 */
typedef struct {
    current_control_state_t current;
#if BOARD_JOINT_MODE
    joint_state_t joint;
#endif
#if BOARD_JOINT_COGGING == 2
    int16_t cogging_uA;
#endif
#if BOARD_SPEED_LOOP
    speed_state_t speed;
#endif
} controller_state_t;
static controller_state_t state, pending_state;

#if !BOARD_DQ_VECTOR_DIAGNOSTIC
#if BOARD_REF_CURRENT_LOOP && (BOARD_DQ_REFERENCE_MA == 20 || BOARD_DQ_REFERENCE_MA == 60)
#define CURRENT_KP (BOARD_REF_KP_MILLI * 0.001f)
#define CURRENT_KI ((float)BOARD_REF_KI)
#else
#define CURRENT_KP 0.5f
#define CURRENT_KI 150.0f
#endif
static const current_control_config_t config={{CURRENT_KP,CURRENT_KI,200.0f},{CURRENT_KP,CURRENT_KI,200.0f},
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 3
    JOINT_CURRENT_LIMIT_A,0.721687836f,0.00099f,0.00101f};
#elif defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 2
    JOINT_CURRENT_LIMIT_A,0.259807621f,0.00099f,0.00101f};
#elif BOARD_DQ_REFERENCE_MA == 60
    0.06f,0.10f,0.00099f,0.00101f};
#else
    0.04f,0.0577350269f,0.00099f,0.00101f};
#endif
#endif
#if BOARD_DQ_REFERENCE_MA == 60
/* 在最后 55 ms 保持零参考，观察实际反馈的回零时间。 */
static float current_reversal_A(uint32_t elapsed_us)
{
    const float slope = 0.060f / 40000.0f;
    if (elapsed_us < 40000u) { return elapsed_us * slope; }
    if (elapsed_us < 60000u) { return 0.060f; }
    if (elapsed_us < 140000u) { return 0.060f - (elapsed_us - 60000u) * slope; }
    if (elapsed_us < 155000u) { return -0.060f; }
    if (elapsed_us < 195000u) { return -(float)(195000u - elapsed_us) * slope; }
    return 0.0f;
}
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
/* 四点窗口85ms，留额外采样位置；无空间时标无效，不影响原故障路径。 */
typedef struct {uint16_t duty;int16_t ref_u,ref_v,candidate_u,candidate_v;} shadow_point_t;
static shadow_point_t shadow_points[90];
static ref_shadow_kernel_t shadow_kernel[2][BOARD_DQ_CAL_POINTS];
static const uint16_t shadow_duties[BOARD_DQ_CAL_POINTS] = BOARD_DQ_CAL_DUTIES;
static uint16_t source_duty;
static bool shadow_ready,history_ok;
static float ref_state;

static shadow_point_t make_shadow(unsigned j,float *history,float u,float v)
{
    float du,dv;
    ref_shadow_step(&shadow_kernel[diag_trace_adc_phase()==250u ? 1u : 0u][j],history,&du,&dv);
    return (shadow_point_t){shadow_duties[j],ref_shadow_record(du),
        ref_shadow_record(dv),ref_shadow_record(u-du),
        ref_shadow_record(v-dv)};
}
#endif
#if BOARD_REF_CURRENT_LOOP
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 3
#define REF_CCR_STEP 4u
#elif BOARD_DQ_REFERENCE_MA == 60
#define REF_CCR_STEP 2u
#else
#define REF_CCR_STEP 1u
#endif
#define REF_CCR_COUNT ((BOARD_DQ_CCR_MAX - BOARD_DQ_CCR_MIN) / REF_CCR_STEP + 1u)
_Static_assert((BOARD_DQ_CCR_MAX - BOARD_DQ_CCR_MIN) % REF_CCR_STEP == 0u, "REF table must include both PWM bounds");
static float ref_ap[REF_CCR_COUNT],ref_end[REF_CCR_COUNT],ref_gain,ref_ap_gain,live_ref_state;
static bool ref_ready,source_valid;
static board_pwm_ticks_t ref_source;
/* 宽 PWM 工况按 4 tick 预计算，实时仅线性插值。调用前已检查 CCR 边界。 */
static inline float ref_bias_at_ccr(const float *table, unsigned ccr)
{
    const unsigned offset = ccr - BOARD_DQ_CCR_MIN;
    const unsigned node = offset / REF_CCR_STEP;
#if REF_CCR_STEP > 1u
    const unsigned remainder = offset % REF_CCR_STEP;
    if (remainder != 0u) {
        return table[node] + (table[node + 1u] - table[node]) * (remainder * (1.0f / REF_CCR_STEP));
    }
#endif
    return table[node];
}
#if !BOARD_JOINT_MODE
typedef struct {uint16_t u,v,w;int16_t bias_u,bias_v,corr_u,corr_v;} ref_record_t;
static ref_record_t ref_records[TRACE_COUNT],ref_candidate;
#endif
#endif
static char line[236]; /* 位置模式：5字节前缀、25个9字节字段、4字节CRC和CRLF。 */
static unsigned line_length;
static int16_t milli(float value) {
#if BOARD_REF_CURRENT_LOOP
    return ref_round_i16(value*1000.0f);
#else
    return (int16_t)lroundf(value*1000.0f);
#endif
}

/** 准备阶段预计算当前 CCR 范围的每相贡献，实时不计算指数项。 */
void current_loop_init(void)
{
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    /* Cref=10nF仅为假设，ref_tau=0，G*Rshunt=1V/A，参数仅用于shadow。 */
    ref_shadow_parameters_t p={1e4,1e4,1.02e6,1.02e6,1e-8,12.0,1.0,1.0};
    shadow_ready=true;
    for(unsigned side=0;side<2;side++)for(unsigned j=0;j<BOARD_DQ_CAL_POINTS;j++){
        uint16_t d=shadow_duties[j];
        if(!ref_shadow_prepare(&shadow_kernel[side][j],p,d,d,d,side ? 250u : 225u)){shadow_ready=false;}
    }
#endif
#if BOARD_REF_CURRENT_LOOP
    ref_shadow_parameters_t p={1e4,1e4,1.02e6,1.02e6,1e-8,12.0,1.0,1.0};
    ref_ready=true;
    for(unsigned j=0;j<REF_CCR_COUNT;j++){
        ref_shadow_kernel_t k;
        if(!ref_shadow_prepare(&k,p,(uint16_t)(BOARD_DQ_CCR_MIN+j*REF_CCR_STEP),0u,0u,250u)){ref_ready=false;break;}
        ref_ap[j]=k.aperture_bias;ref_end[j]=k.end_bias;
        ref_gain=k.end_gain;ref_ap_gain=k.aperture_gain;
    }
#endif
    device_failure.reason=0u;device_pending=false;
    used=exported=benchmark_step=0u;generation=0u;
    maximum_compute=maximum_latency=action_start=0u;offset=(sensor_offset_t){0};
    queued=inflight=benchmark_failed=false;header_pending=true;trip_pending=false;first_trip.reason=0u;
    state=(controller_state_t){0};
    diag_trace_init(); /* 诊断记录与闭环状态同源复位，不跨启动沿用旧证据。 */
}
bool current_loop_timing_failed(void) { return benchmark_failed; }
bool current_loop_is_ready(void) {
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    /* 固定PWM诊断不执行启动合成计时；bench保持0，真实动作的200us检查仍执行。 */
    bool prepared=shadow_ready && (diag_trace_adc_phase()==225u || diag_trace_adc_phase()==250u);
#elif BOARD_REF_CURRENT_LOOP
    bool prepared=ref_ready;
#else
    bool prepared=benchmark_step==32u && !benchmark_failed;
#endif
    return prepared && calibration.source_sampling_profile==BOARD_SAMPLING_PROFILE_ID;
}
/** 新动作复制静态零偏、清PI/REF动态初态；必须以本代次的首次900加载UEV为起点。 */
void current_loop_begin(uint32_t next_generation,sensor_offset_t next_offset)
{
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    ref_state=0;history_ok=shadow_ready;
#endif
#if BOARD_REF_CURRENT_LOOP
    live_ref_state=0.0f;source_valid=false;
#endif
    generation=next_generation;offset=next_offset;used=exported=0u;
    action_start=0u;queued=inflight=false;trip_pending=false;first_trip.reason=0u;state=(controller_state_t){0};
#if BOARD_JOINT_MODE
    applied_count=0u;
    maximum_compute=maximum_latency=0u;
#endif
    diag_trace_begin(next_generation); /* 冻结动作前样本，启动/动作段从此开始记录。 */
}
void current_loop_abort(void)
{
    bool had_request=generation!=0u || queued || inflight;
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    ref_state=0.0f;history_ok=false;
#endif
#if BOARD_REF_CURRENT_LOOP
    live_ref_state=0.0f;source_valid=false;
#endif
    generation=0u;queued=inflight=false;state=(controller_state_t){0};
    diag_trace_stop(); /* 安排有限恢复窗口；不恢复输出，不清除已记录证据。 */
    if (had_request) { header_pending=true; } /* 后续FAULT采样不能反复抢占有限记录导出。 */
}
void current_loop_capture_trip(unsigned reason,const motor_sample_t *sample,int32_t detail)
{
    uint32_t mask=board_enter_critical();
    board_disable_output(); /* 不让记录工作延迟MOE撤销；不改变runtime故障/资格所有权。 */
    if (generation && !first_trip.reason && sample!=NULL) {
        first_trip.reason=reason;first_trip.sequence=sample->sequence;first_trip.t=sample->current_completed_us;
        first_trip.u=sample->raw_current_u_count;first_trip.v=sample->raw_current_v_count;
        first_trip.angle=sample->encoder.raw_angle_count;first_trip.detail=detail;trip_pending=true;
        diag_trace_freeze(reason,sample->sequence); /* 首次保护只冻结一次，后续故障采样不改记录。 */
    }
    board_leave_critical(mask);
}

/** ADC持锁调用：保存完整样本与实际生效CCR；有未消费包或未确认提交则拒绝覆盖。 */
void current_loop_queue(const motor_sample_t *sample, const current_loop_context_t *context)
{
    if (!generation) { return; }
    if (queued || inflight) { motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return; }
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    source_duty=board_ref_active_duty(generation);
#endif
#if BOARD_REF_CURRENT_LOOP
    source_valid=board_ref_current_ticks(generation,&ref_source);
#endif
    mailbox=*sample;
    mailbox_context=*context;
    queued=true;
#if BOARD_REF_CURRENT_LOOP
    board_request_current_irq();
#endif
}

/** 默认只由PendSV调用：锁内取包，锁外REF补偿/PI，再短锁检查代次并提交预装。记录cost只观测，不作为REF人工预算门禁。 */
void current_loop_poll(void)
{
#if !BOARD_DQ_VECTOR_DIAGNOSTIC && !BOARD_REF_CURRENT_LOOP
    if (!generation && benchmark_step<32u && !benchmark_failed) {
        current_control_state_t trial={(benchmark_step & 1u) ? 1.0f : 0.0f,(benchmark_step & 2u) ? -1.0f : 0.0f};
        current_control_output_t result;
        current_control_input_t input={0.01f,-0.02f,(float)benchmark_step*0.2f,0.0f,0.04f,12.0f,0.001f};
        uint32_t began=board_get_time_us();
        bool ok=current_control_step_bounded(&trial,config,input,&result);
        uint32_t elapsed=board_get_time_us()-began;
        if (elapsed>maximum_compute) { maximum_compute=elapsed; }
        if (!ok || elapsed>200u) { benchmark_failed=true;header_pending=true;return; }
        ++benchmark_step;if (benchmark_step==32u) { header_pending=true; }return;
    }
#endif
    uint32_t mask=board_enter_critical();
    if (!generation || !queued || inflight) { board_leave_critical(mask);return; }
    motor_sample_t sample=mailbox;
    current_loop_context_t context=mailbox_context;
    uint32_t mine=generation;
    queued=false;
#if BOARD_JOINT_MODE
    unsigned count=applied_count;
    uint32_t dt=count ? sample.current_completed_us-last_sample_us : 1000u;
    bool sequence_ok=!count || sample.sequence-last_sample_sequence==1u;
#else
    /* 历史模式逐拍导出，最近一条记录就是最近一拍有效输入。 */
    unsigned count=used;
    uint32_t dt=count ? sample.current_completed_us-points[count-1u].t : 1000u;
    bool sequence_ok=!count || sample.sequence-points[count-1u].sequence==1u;
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    uint16_t sample_duty=source_duty;
    float next_ref_state=ref_state;
    bool next_history_ok=history_ok;
#endif
#if BOARD_REF_CURRENT_LOOP
    bool valid_ref=source_valid;board_pwm_ticks_t applied=ref_source;
    float ref_next=live_ref_state;
#endif
    controller_state_t next=state;
    board_leave_critical(mask);
    uint32_t began=board_get_time_us();
    if (!sequence_ok || dt<990u || dt>1010u
#if !BOARD_REF_CURRENT_LOOP
        || began-sample.current_completed_us>250u
#endif
        ) { motor_runtime_latch_fault(MOTOR_FAULT_SAMPLE);return; }
    uint32_t elapsed=sample.current_completed_us-context.started_us;
#if !BOARD_DQ_VECTOR_DIAGNOSTIC && !BOARD_JOINT_MODE && BOARD_DQ_REFERENCE_MA != 60
    float ramp=elapsed<BOARD_DQ_RAMP_US ? (float)elapsed/(float)BOARD_DQ_RAMP_US
        : (elapsed<BOARD_DQ_ACTION_US-BOARD_DQ_RAMP_US ? 1.0f : ((float)BOARD_DQ_ACTION_US-(float)elapsed)/(float)BOARD_DQ_RAMP_US);
    if (ramp<0.0f) { ramp=0.0f; }
#endif
    /* U/V符号+1由先前独立固定矢量响应支持；名义增益不等于绝对安培校准。 */
    float u=((float)sample.raw_current_u_count-(float)offset.sum_u_count/(float)SENSOR_OFFSET_SAMPLE_COUNT)*BOARD_NOMINAL_A_PER_COUNT;
    float v=((float)sample.raw_current_v_count-(float)offset.sum_v_count/(float)SENSOR_OFFSET_SAMPLE_COUNT)*BOARD_NOMINAL_A_PER_COUNT;
#if BOARD_REF_CURRENT_LOOP
    if(!valid_ref || (!count && elapsed>=1000u) || applied.u<BOARD_DQ_CCR_MIN || applied.u>BOARD_DQ_CCR_MAX
        || applied.v<BOARD_DQ_CCR_MIN || applied.v>BOARD_DQ_CCR_MAX || applied.w<BOARD_DQ_CCR_MIN || applied.w>BOARD_DQ_CCR_MAX){motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;}
    float predicted=ref_ap_gain*ref_next+ref_bias_at_ccr(ref_ap,applied.u)+ref_bias_at_ccr(ref_ap,applied.v);
    ref_next=ref_gain*ref_next+ref_bias_at_ccr(ref_end,applied.u)+ref_bias_at_ccr(ref_end,applied.v);
    float corrected_u=u-predicted,corrected_v=v-predicted;
#if !BOARD_JOINT_MODE
    ref_record_t record={applied.u,applied.v,applied.w,ref_shadow_record(predicted),ref_shadow_record(predicted),
        ref_shadow_record(corrected_u),ref_shadow_record(corrected_v)};
#endif
    u=corrected_u;v=corrected_v;
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    shadow_point_t observer={UINT16_MAX,0,0,0,0};
    if(!count && elapsed>=1000u){next_history_ok=false;}
    unsigned j=0;
    while(j<BOARD_DQ_CAL_POINTS && shadow_duties[j]!=sample_duty){++j;}
    if(j==BOARD_DQ_CAL_POINTS || (diag_trace_adc_phase()!=225u && diag_trace_adc_phase()!=250u)){next_history_ok=false;}
    if(next_history_ok){
        observer=make_shadow(j,&next_ref_state,u,v);
    }
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    current_control_output_t result={0};
    bool ok=ref_shadow_observe(u,v,sample.encoder.raw_angle_count,calibration.zero_count,calibration.pole_pairs,
        &result.measured.current_d_A,&result.measured.current_q_A);
    /* 将动作记录用到的dq量化也包括在准备基准和动作计时内。 */
    int16_t observed_d=milli(result.measured.current_d_A),observed_q=milli(result.measured.current_q_A);
    (void)next;
#else
#if BOARD_REF_CURRENT_LOOP
    int32_t phase_count=((int32_t)sample.encoder.raw_angle_count-calibration.zero_count)*calibration.pole_pairs;
    phase_count%=16384;if(phase_count<0)phase_count+=16384;
    float theta=(float)phase_count*0.000383495197f;
#else
    float theta=fmodf((float)((int32_t)sample.encoder.raw_angle_count-calibration.zero_count)
        *calibration.pole_pairs*calibration.direction*0.000383495197f,6.2831853072f);
    if (theta<0.0f) { theta+=6.2831853072f; }
#endif
#if BOARD_JOINT_MODE
    loop_point_t prepared={.t=sample.current_completed_us,.sequence=sample.sequence};
    if (count % JOINT_DIVIDER == 0u) {
        const float pole=BOARD_JOINT_MODE==1 ? 0.0f : (BOARD_JOINT_ESO==1 ? 0.90f : (BOARD_JOINT_ESO==2 ? 0.80f : 0.65f));
        uint32_t outer_elapsed=count * 1000u;
        joint_sample_t outer=joint_observe(&next.joint,outer_elapsed,context.position_count*JOINT_COUNT_RAD,pole);
        float control;
#if BOARD_JOINT_COGGING
        const joint_reference_t reference=cogging_reference(outer_elapsed);
        prepared.raw_angle=sample.encoder.raw_angle_count;
#else
        const joint_reference_t reference=joint_reference(outer_elapsed);
#endif
#if BOARD_JOINT_MODE == 3
        uint32_t solve_start=board_get_time_us();
        joint_mpc_result_t plan;
        const float angle_limit=BOARD_JOINT_BOUNDARY ? JOINT_BOUNDARY_CASE_LIMIT_RAD : JOINT_PREDICTION_LIMIT_RAD;
        bool feasible=joint_mpc(&next.joint,&outer,angle_limit,&plan);
        prepared.solve_us=(uint16_t)(board_get_time_us()-solve_start);
        if (!feasible) {
            current_loop_capture_trip(10u,&sample,prepared.solve_us);
            motor_runtime_latch_fault(MOTOR_FAULT_EXPERIMENT);return;
        }
        control=plan.control_A;
        if (plan.angle_limited) { prepared.flags=JOINT_TRACE_ANGLE_LIMITED; }
#else
        control=joint_pi(&next.joint,&outer,reference,BOARD_JOINT_MODE==2);
#endif
        /* 仅在 PI/MPC 完成计算后注入，所有模式的控制器均只使用固定余量。 */
        float pulse=BOARD_JOINT_PULSE ? joint_disturbance(outer_elapsed) : 0.0f;
        if (BOARD_JOINT_PULSE==2) { pulse=-pulse; }
#if BOARD_JOINT_COGGING == 2
        next.cogging_uA=cogging_next_uA(prepared.raw_angle,next.cogging_uA);
        prepared.cogging_uA=next.cogging_uA;
#endif
#if BOARD_JOINT_COGGING
        const float injection_A=prepared.cogging_uA * 0.000001f;
#else
        const float injection_A=pulse;
#endif
        joint_apply(&next.joint,&outer,control,injection_A);
        prepared.position_count=context.position_count;
        prepared.target_urad=(uint32_t)(int32_t)(reference.position_rad*1000000.0f);
        prepared.reference_counts=ref_round_i16(next.joint.applied_A*(1000000.0f / JOINT_REFERENCE_UA_PER_COUNT));
        prepared.pulse_uA=ref_round_i16(pulse*1000000.0f);
        /* 记录本模式用于控制的速度反馈，便于离线复现 PI/MPC 输出。 */
        prepared.speed_mrad_s=milli(BOARD_JOINT_MODE==3 ? next.joint.speed_hat : outer.speed_rad_s);
        prepared.disturbance_uA=(int32_t)(next.joint.disturbance_hat*(1000000.0f/JOINT_NOMINAL_GAIN));
    }
    float iq_ref_A=next.joint.applied_A;
#elif BOARD_SPEED_LOOP
    speed_step(&next.speed, &context, ramp);
    float iq_ref_A = next.speed.iq_ref_A;
#elif BOARD_CURRENT_FRF_HZ
    unsigned phase=(count * (BOARD_CURRENT_FRF_HZ / 20u)) % 50u;
    float iq_ref_A = frf_sine_uA[phase] * (0.000001f * ramp);
#elif BOARD_DQ_REFERENCE_MA == 60
    float iq_ref_A = current_reversal_A(elapsed);
#else
    float iq_ref_A = (float)BOARD_DQ_REFERENCE_MA * 0.001f * ramp;
#endif
    current_control_input_t input={u,v,theta,0.0f,iq_ref_A,12.0f,(float)dt*0.000001f};
    current_control_output_t result;
#if BOARD_REF_CURRENT_LOOP
    bool ok=current_control_step_phase14(&next.current,config,input,(unsigned)phase_count,&result);
#else
    bool ok=current_control_step_bounded(&next.current,config,input,&result);
#endif
#endif
    if(!ok){motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;}
#if BOARD_REF_CURRENT_LOOP
    /* 失败的core没有可供量化的输出。所有成功路径量化必须在计时结束前完成。 */
    board_pwm_ticks_t ticks={(uint16_t)ref_round_i16(result.modulation.duty_u*1800.0f),
        (uint16_t)ref_round_i16(result.modulation.duty_v*1800.0f),
        (uint16_t)ref_round_i16(result.modulation.duty_w*1800.0f),144u};
#if BOARD_JOINT_MODE
    prepared.iq_mA=milli(result.measured.current_q_A);
    prepared.flags|=(uint16_t)result.modulation.is_voltage_limited;
#else
    loop_point_t prepared={sample.current_completed_us,sample.sequence,milli(result.measured.current_d_A),
        milli(result.measured.current_q_A),milli(input.reference_q_A),milli(result.modulation.limited_voltage_d_V),
        milli(result.modulation.limited_voltage_q_V),0u,0u,(uint16_t)result.modulation.is_voltage_limited,
        sample.encoder.raw_angle_count,0u,sample.raw_current_u_count,sample.raw_current_v_count
#if BOARD_POSITION_LOOP
        , context.position_count, next.speed.speed_ref_mrad_s
#endif
    };
#endif
    /* 这些检查也属于提交前工作；越界绝不通过整数转换折回有效CCR。 */
    if(!(result.modulation.duty_u>=0.0f && result.modulation.duty_u<=1.0f
        && result.modulation.duty_v>=0.0f && result.modulation.duty_v<=1.0f
        && result.modulation.duty_w>=0.0f && result.modulation.duty_w<=1.0f)){
        motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;
    }
#endif
#if !BOARD_DQ_VECTOR_DIAGNOSTIC
    /* 闭环构建：dq绝对值只作硬件保护(1.2A≈80%额定)，不再是80mA实验诊断线；
     * 跟踪误差40mA保留，只在100ms后判，避免过渡期误触发。
     * 诊断构建跳过：已知共模测量偏移使max(|id|,|iq|)>=87mA必然越线(#26)，
     * id/iq仍逐点记录，原始ADC门限由motor_runtime按构建模式独立检查（默认REF沿用1500count含推算W，未作硬件安全认证）。 */
    const float measured_d_A = result.measured.current_d_A;
    const float measured_q_A = result.measured.current_q_A;
    const float tracking_error_A = measured_q_A - input.reference_q_A;
    unsigned trip_reason = 0u;
    float trip_current_A = 0.0f;
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST >= 2
    /* 1.5 A/s 指令斜坡在名义 5.5 Ω、Ki=150 下约有 55 mA 动态误差。 */
    const float tracking_limit_A = 0.070f;
#else
    const float tracking_limit_A = 0.040f;
#endif
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 3
    if (measured_d_A*measured_d_A + measured_q_A*measured_q_A > 1.0f) {
        const bool d_dominant = fabsf(measured_d_A) > fabsf(measured_q_A);
        trip_reason = d_dominant ? 7u : 8u;
        trip_current_A = d_dominant ? measured_d_A : measured_q_A;
    }
#else
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 2
    const float axis_limit_A = 0.35f;
#else
    const float axis_limit_A = 1.2f;
#endif
    if (fabsf(measured_d_A) > axis_limit_A) {
        trip_reason = 7u;
        trip_current_A = measured_d_A;
    } else if (fabsf(measured_q_A) > axis_limit_A) {
        trip_reason = 8u;
        trip_current_A = measured_q_A;
    }
#endif
    if (!trip_reason && elapsed > 100000u && fabsf(tracking_error_A) > tracking_limit_A) {
        trip_reason = 9u;
        trip_current_A = tracking_error_A;
    }
    if (trip_reason) {
        current_loop_capture_trip(trip_reason,&sample,milli(trip_current_A));
        motor_runtime_latch_fault(MOTOR_FAULT_EXPERIMENT);return;
    }
#endif
    mask=board_enter_critical();
    bool still_current=generation==mine && motor_runtime_current_is_active(mine);
    board_leave_critical(mask);
    if (!still_current) { return; }
    uint32_t computed=board_get_time_us();uint32_t cost=computed-began;
    if (cost>maximum_compute) { maximum_compute=cost; }
    /* REF闭环只统计耗时；真实周期身份/跨UEV一致性由board提交层检查。 */
    if (
#if !BOARD_REF_CURRENT_LOOP
        cost>200u || computed-sample.current_completed_us>450u ||
#endif
        used>=TRACE_COUNT) {
        motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;
    }

#if BOARD_DQ_VECTOR_DIAGNOSTIC
    /* 四点标定：只取当前坐标与原始计数；不采用PI计算的电压或积分，不再提交三相CCR更新。
     * 动作内占空比由motor_runtime按样本时间逐点切换，记录latency0表示没有新的控制提交。 */
    mask=board_enter_critical();
    if (generation==mine && motor_runtime_current_sample_matches(mine,sample.sequence,sample.current_completed_us)) {
        ref_state=next_ref_state;history_ok=next_history_ok;
        if(used<90u){shadow_points[used]=observer;}
        points[used++]=(loop_point_t){sample.current_completed_us,sample.sequence,observed_d,
            observed_q,0,0,0,(uint16_t)cost,0u,0u,sample.encoder.raw_angle_count,
            context.commanded_duty,sample.raw_current_u_count,sample.raw_current_v_count};
        action_start=context.started_us;
    }
    board_leave_critical(mask);return;
#else
#if !BOARD_REF_CURRENT_LOOP
    board_pwm_ticks_t ticks={(uint16_t)lroundf(result.modulation.duty_u*1800.0f),
        (uint16_t)lroundf(result.modulation.duty_v*1800.0f),(uint16_t)lroundf(result.modulation.duty_w*1800.0f),144u};
#endif
    mask=board_enter_critical();
    if (generation!=mine || !motor_runtime_current_is_active(mine)) { board_leave_critical(mask);return; }
#if BOARD_REF_CURRENT_LOOP
    live_ref_state=ref_next;
#if !BOARD_JOINT_MODE
    ref_candidate=record;
#endif
#endif
    pending_state=next;
#if BOARD_REF_CURRENT_LOOP
#if BOARD_SPEED_LOOP
    prepared.speed_centi_rad_s = next.speed.initialized ? next.speed.speed_centi_rad_s : INT16_MIN;
#endif
    prepared.compute=(uint16_t)cost;candidate_point=prepared;
#else
    candidate_point=(loop_point_t){sample.current_completed_us,sample.sequence,milli(result.measured.current_d_A),
        milli(result.measured.current_q_A),milli(input.reference_q_A),milli(result.modulation.limited_voltage_d_V),
        milli(result.modulation.limited_voltage_q_V),(uint16_t)cost,0u,(uint16_t)result.modulation.is_voltage_limited,
        sample.encoder.raw_angle_count,0u,sample.raw_current_u_count,sample.raw_current_v_count};
#endif
    inflight=true;
    if (!board_submit_current(ticks,mine,sample.sequence,sample.current_completed_us)) {
        motor_runtime_latch_fault(MOTOR_FAULT_DEVICE);
    } else { action_start=context.started_us; }
    board_leave_critical(mask);
#endif
}

/** 板层在预期自然UEV确认后持锁调用：此时才采纳临时积分和记录；提前写CCR不等于控制已生效。 */
bool current_loop_applied(uint32_t mine,uint32_t sequence,uint32_t event_us)
{
    if (!generation || generation!=mine || !inflight || sequence!=candidate_point.sequence || used>=TRACE_COUNT
#if !BOARD_REF_CURRENT_LOOP
        || event_us-candidate_point.t<740u || event_us-candidate_point.t>810u
#endif
        ) { return false; }
    state=pending_state;candidate_point.latency=(uint16_t)(event_us-candidate_point.t);
    if (candidate_point.latency>maximum_latency) { maximum_latency=candidate_point.latency; }
#if BOARD_JOINT_MODE
    last_sample_us=candidate_point.t;
    last_sample_sequence=candidate_point.sequence;
    if (applied_count++ % JOINT_DIVIDER == 0u) { points[used++]=candidate_point; }
#else
#if BOARD_REF_CURRENT_LOOP
    ref_records[used]=ref_candidate;
#endif
    points[used++]=candidate_point;
#endif
    inflight=false;return true;
}

static void word(uint32_t value)
{
    for (unsigned j=0u;j<8u;++j) { line[line_length++]=serial_hex_digit(value,28u-4u*j); }
    line[line_length++]=',';
}
/** main停机后调用：每轮只发一帧，优先首次P1K原因，再P1D头/点；格式化不进控制IRQ。 */
bool current_loop_report_poll(void)
{
    if (motor_runtime_output_is_busy() || board_serial_is_busy()) { return false; }
    if (!device_pending && !header_pending && !trip_pending && exported>=used && !diag_trace_pending()) { return false; }
    bool sending_device=device_pending;
    bool sending_header=!sending_device && header_pending,sending_trip=!sending_device && !sending_header && trip_pending;
    line_length=5u;
    if(sending_device){
        memcpy(line,"P1K1,",5u);word(BOARD_DQ_PROFILE_ID);word(device_failure.reason);
        word(device_failure.sequence);word(device_failure.t);word(device_failure.detail);
    } else if (sending_header) {
#if BOARD_JOINT_MODE
        memcpy(line,"P1J0,",5u);word(BOARD_DQ_PROFILE_ID);
        word(BOARD_JOINT_MODE==1 ? 0u : BOARD_JOINT_ESO);word(BOARD_JOINT_PULSE);
        word(used);word(action_start);word(JOINT_PERIOD_US);word(JOINT_ACTION_US);
        word(maximum_compute);word(maximum_latency);
#else
        memcpy(line,"P1D0,",5u);word(BOARD_DQ_VECTOR_DIAGNOSTIC && diag_trace_adc_phase()==250u ? 0x00040006u : BOARD_DQ_PROFILE_ID);
#if BOARD_POSITION_LOOP
        word(BOARD_POSITION_TARGET_COUNT);
#elif BOARD_SPEED_LOOP
        word(BOARD_SPEED_TARGET_MRAD_S);
#elif BOARD_CURRENT_FRF_HZ
        word(BOARD_CURRENT_FRF_HZ);
#else
        word((uint32_t)BOARD_DQ_REFERENCE_MA);
#endif
        word(used);
        word(maximum_compute);word(maximum_latency);word(benchmark_step);word(benchmark_failed);word(action_start);
        word(offset.sum_u_count);word(offset.sum_v_count);word(calibration.zero_count);word(calibration.pole_pairs);
#endif
        motor_log_snapshot_t status;motor_action_t action;
        if (!motor_runtime_read_reply(&status,&action)) { return false; }
        word(status.fault_flags);word((uint32_t)action.reason);
    } else if (sending_trip) {
        memcpy(line,"P1E1,",5u);word(first_trip.reason);word(first_trip.sequence);word(first_trip.t);
        word(first_trip.u);word(first_trip.v);word(first_trip.angle);word((uint32_t)first_trip.detail);
    } else if (exported>=used) {
        /* 既有P1D0/P1E1/P1D1布局与顺序不变；原始诊断记录在四点之后独立成块。 */
        return diag_trace_report_poll();
    } else {
#if BOARD_JOINT_MODE
        loop_point_t point=points[exported];
        memcpy(line,"P1J1,",5u);word(exported);word(point.sequence);word(point.t);word(point.target_urad);
        word((uint32_t)(int32_t)point.position_count);
        word((uint32_t)((int32_t)point.reference_counts * (int32_t)JOINT_REFERENCE_UA_PER_COUNT));
        word((uint32_t)(int32_t)point.pulse_uA);word((uint32_t)(int32_t)point.iq_mA);
        word((uint32_t)(int32_t)point.speed_mrad_s);word((uint32_t)point.disturbance_uA);
        word(point.solve_us);word(point.compute);word(point.latency);word(point.flags);
#if BOARD_JOINT_COGGING
        word(point.raw_angle);word((uint32_t)(int32_t)point.cogging_uA);
#endif
#else
        loop_point_t point=points[exported];memcpy(line,"P1D1,",5u);word(exported);word(point.sequence);word(point.t);
        word((uint32_t)(int32_t)point.reference);word((uint32_t)(int32_t)point.id);word((uint32_t)(int32_t)point.iq);
        word((uint32_t)(int32_t)point.vd);word((uint32_t)(int32_t)point.vq);word(point.compute);word(point.latency);word(point.flags);
        word(point.angle);
#if BOARD_SPEED_LOOP
        word(0u); /* REF 模式保留原 duty 占位，速度字段附在 REF 字段之后。 */
#else
        word(point.duty);
#endif
        word(point.raw_u);word(point.raw_v);
#if BOARD_REF_CURRENT_LOOP
        ref_record_t r=ref_records[exported];
        word(r.u);word(r.v);word(r.w);word((uint32_t)(int32_t)r.bias_u);word((uint32_t)(int32_t)r.bias_v);
        word((uint32_t)(int32_t)r.corr_u);word((uint32_t)(int32_t)r.corr_v);
#if BOARD_SPEED_LOOP
        word((uint32_t)(int32_t)point.speed_centi_rad_s);
#endif
#if BOARD_POSITION_LOOP
        word((uint32_t)(int32_t)point.position_count);
        word((uint32_t)(int32_t)point.speed_ref_mrad_s);
#endif
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
        shadow_point_t s=exported<90u ? shadow_points[exported] : (shadow_point_t){UINT16_MAX,0,0,0,0};
        word(s.duty);word((uint32_t)(int32_t)s.ref_u);word((uint32_t)(int32_t)s.ref_v);
        word((uint32_t)(int32_t)s.candidate_u);word((uint32_t)(int32_t)s.candidate_v);
#endif
#endif
    }
    line_length=serial_finish_line(line,line_length);
    if (board_start_serial_write(line,line_length)) { if(sending_device){device_pending=false;} else if (sending_header) { header_pending=false; } else if (sending_trip) { trip_pending=false; } else { ++exported; }return true; }
    return false;
}
#endif
