/** 阅读定位：REF电流环桥接：默认Q20由PendSV独占PI，ADC只交单槽包；共享邮箱/代次/提交用保存恢复PRIMASK的短临界区，数学运算不持锁。main只导出停机记录。历史normal/diag路径由编译宏隔离，不能把其启动benchmark说明套到默认REF。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** 当前闭环实验仅使用明确候选p7/d+1/z，非已验证标定；无速度/位置闭环。 */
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
#define TRACE_COUNT 256u
/* 只保留一次250ms瞬态，7168字节；导出后不返还PA12资格。 */
typedef struct { uint32_t t,sequence; int16_t id,iq,reference,vd,vq;
    uint16_t compute,latency,flags,angle,duty,raw_u,raw_v; } loop_point_t;
static loop_point_t points[TRACE_COUNT],candidate_point;
static volatile unsigned used,benchmark_step;
static unsigned exported;
static volatile uint32_t generation;
static uint32_t last_sequence,last_sample_us,requested_sequence;
static uint32_t maximum_compute,maximum_latency,action_start;
static sensor_offset_t offset;
/* 显式加载到RAM的实验候选；来源为31-17-27保持角7453，不作Flash持久标定。 */
static struct { uint32_t source_sampling_profile; uint16_t zero_count; uint8_t pole_pairs; int8_t direction; } calibration;
static motor_sample_t mailbox;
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
static current_control_state_t state,pending_state;
#if !BOARD_DQ_VECTOR_DIAGNOSTIC
#if BOARD_REF_CURRENT_LOOP && BOARD_DQ_REFERENCE_MA == 20
#define CURRENT_KP (BOARD_REF_KP_MILLI * 0.001f)
#else
#define CURRENT_KP 0.5f
#endif
static const current_control_config_t config={{CURRENT_KP,150.0f,200.0f},{CURRENT_KP,150.0f,200.0f},
    0.04f,0.0577350269f,0.00099f,0.00101f};
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
/* 四点窗口85ms，留额外采样位置；无空间时标无效，不影响原故障路径。 */
typedef struct {uint16_t duty;int16_t ref_u,ref_v,candidate_u,candidate_v;} shadow_point_t;
static shadow_point_t shadow_points[90];
static ref_shadow_kernel_t shadow_kernel[2][4];
static const uint16_t shadow_duties[4]={0,540,900,1260};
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
static float ref_ap[BOARD_DQ_CCR_COUNT],ref_end[BOARD_DQ_CCR_COUNT],ref_gain,ref_ap_gain,live_ref_state;
static bool ref_ready,source_valid;
static board_pwm_ticks_t ref_source;
typedef struct {uint16_t u,v,w;int16_t bias_u,bias_v,corr_u,corr_v;} ref_record_t;
static ref_record_t ref_records[TRACE_COUNT],ref_candidate;
#endif
static char line[232];
static unsigned line_length;
static int16_t milli(float value) {
#if BOARD_REF_CURRENT_LOOP
    return ref_round_i16(value*1000.0f);
#else
    return (int16_t)lroundf(value*1000.0f);
#endif
}

/** 准备阶段预计算848..952每相贡献核，实时不跑exp；Reset清记录/状态，不使能。 */
void current_loop_init(void)
{
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    /* Cref=10nF仅为假设，ref_tau=0，G*Rshunt=1V/A，参数仅用于shadow。 */
    ref_shadow_parameters_t p={1e4,1e4,1.02e6,1.02e6,1e-8,12.0,1.0,1.0};
    shadow_ready=true;
    for(unsigned side=0;side<2;side++)for(unsigned j=0;j<4;j++){
        uint16_t d=shadow_duties[j];
        if(!ref_shadow_prepare(&shadow_kernel[side][j],p,d,d,d,side ? 250u : 225u)){shadow_ready=false;}
    }
#endif
#if BOARD_REF_CURRENT_LOOP
    ref_shadow_parameters_t p={1e4,1e4,1.02e6,1.02e6,1e-8,12.0,1.0,1.0};
    ref_ready=true;
    for(unsigned j=0;j<BOARD_DQ_CCR_COUNT;j++){
        ref_shadow_kernel_t k;
        if(!ref_shadow_prepare(&k,p,(uint16_t)(BOARD_DQ_CCR_MIN+j),0u,0u,250u)){ref_ready=false;break;}
        ref_ap[j]=k.aperture_bias;ref_end[j]=k.end_bias;
        ref_gain=k.end_gain;ref_ap_gain=k.aperture_gain;
    }
#endif
    device_failure.reason=0u;device_pending=false;
    used=exported=benchmark_step=0u;generation=last_sequence=last_sample_us=0u;
    calibration.source_sampling_profile=0x00030001u;calibration.zero_count=7453u;
    calibration.pole_pairs=7u;calibration.direction=1;
    maximum_compute=maximum_latency=action_start=requested_sequence=0u;offset=(sensor_offset_t){0};
    queued=inflight=benchmark_failed=false;header_pending=true;trip_pending=false;first_trip.reason=0u;
    state=(current_control_state_t){0};pending_state=state;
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
    return prepared && calibration.source_sampling_profile==BOARD_SAMPLING_PROFILE_ID && calibration.pole_pairs==7u
        && calibration.direction==1 && calibration.zero_count==7453u;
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
    generation=next_generation;offset=next_offset;used=exported=0u;last_sequence=last_sample_us=0u;
    action_start=0u;queued=inflight=false;trip_pending=false;first_trip.reason=0u;state=(current_control_state_t){0};pending_state=state;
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
    generation=0u;queued=inflight=false;state=(current_control_state_t){0};pending_state=state;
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
void current_loop_queue(const motor_sample_t *sample)
{
    if (!generation) { return; }
    if (queued || inflight || sample==NULL) { motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return; }
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    source_duty=board_ref_active_duty(generation);
#endif
#if BOARD_REF_CURRENT_LOOP
    source_valid=board_ref_current_ticks(generation,&ref_source);
#endif
    mailbox=*sample;queued=true;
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
    motor_sample_t sample=mailbox;uint32_t mine=generation;queued=false;
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    uint16_t sample_duty=source_duty;
    float next_ref_state=ref_state;
    bool next_history_ok=history_ok;
#endif
#if BOARD_REF_CURRENT_LOOP
    bool valid_ref=source_valid;board_pwm_ticks_t applied=ref_source;
    float ref_next=live_ref_state;
#endif
    current_control_state_t next=state;board_leave_critical(mask);
    uint32_t began=board_get_time_us();
    uint32_t dt=last_sample_us ? sample.current_completed_us-last_sample_us : 1000u;
    if ((last_sample_us && sample.sequence-last_sequence!=1u) || dt<990u || dt>1010u
#if !BOARD_REF_CURRENT_LOOP
        || began-sample.current_completed_us>250u
#endif
        ) { motor_runtime_latch_fault(MOTOR_FAULT_SAMPLE);return; }
    motor_log_snapshot_t status;motor_action_t action;
    if (!motor_runtime_read_reply(&status,&action) || status.state!=MOTOR_RUNTIME_ACTIVE || status.fault_flags) { return; }
    uint32_t elapsed=sample.current_completed_us-action.started_us;
    float ramp=elapsed<25000u ? (float)elapsed/25000.0f : (elapsed<225000u ? 1.0f : (250000.0f-(float)elapsed)/25000.0f);
    if (ramp<0.0f) { ramp=0.0f; }
    /* U/V符号+1由先前独立固定矢量响应支持；名义增益不等于绝对安培校准。 */
    float u=((float)sample.raw_current_u_count-(float)offset.sum_u_count/512.0f)*BOARD_NOMINAL_A_PER_COUNT;
    float v=((float)sample.raw_current_v_count-(float)offset.sum_v_count/512.0f)*BOARD_NOMINAL_A_PER_COUNT;
#if BOARD_REF_CURRENT_LOOP
    if(!valid_ref || (!last_sample_us && elapsed>=1000u) || applied.u<BOARD_DQ_CCR_MIN || applied.u>BOARD_DQ_CCR_MAX
        || applied.v<BOARD_DQ_CCR_MIN || applied.v>BOARD_DQ_CCR_MAX || applied.w<BOARD_DQ_CCR_MIN || applied.w>BOARD_DQ_CCR_MAX){motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;}
    float predicted=ref_ap_gain*ref_next+ref_ap[applied.u-BOARD_DQ_CCR_MIN]+ref_ap[applied.v-BOARD_DQ_CCR_MIN];
    ref_next=ref_gain*ref_next+ref_end[applied.u-BOARD_DQ_CCR_MIN]+ref_end[applied.v-BOARD_DQ_CCR_MIN];
    float corrected_u=u-predicted,corrected_v=v-predicted;
    ref_record_t record={applied.u,applied.v,applied.w,ref_shadow_record(predicted),ref_shadow_record(predicted),
        ref_shadow_record(corrected_u),ref_shadow_record(corrected_v)};
    u=corrected_u;v=corrected_v;
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    shadow_point_t observer={UINT16_MAX,0,0,0,0};
    if(!last_sample_us && elapsed>=1000u){next_history_ok=false;}
    unsigned j=0;
    while(j<4u && shadow_duties[j]!=sample_duty){++j;}
    if(j==4u || (diag_trace_adc_phase()!=225u && diag_trace_adc_phase()!=250u)){next_history_ok=false;}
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
    (void)ramp;(void)next;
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
    current_control_input_t input={u,v,theta,0.0f,(float)BOARD_DQ_REFERENCE_MA*0.001f*ramp,12.0f,(float)dt*0.000001f};
    current_control_output_t result;
#if BOARD_REF_CURRENT_LOOP
    bool ok=current_control_step_phase14(&next,config,input,(unsigned)phase_count,&result);
#else
    bool ok=current_control_step_bounded(&next,config,input,&result);
#endif
#endif
    if(!ok){motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;}
#if BOARD_REF_CURRENT_LOOP
    /* 失败的core没有可供量化的输出。所有成功路径量化必须在计时结束前完成。 */
    board_pwm_ticks_t ticks={(uint16_t)ref_round_i16(result.modulation.duty_u*1800.0f),
        (uint16_t)ref_round_i16(result.modulation.duty_v*1800.0f),
        (uint16_t)ref_round_i16(result.modulation.duty_w*1800.0f),144u};
    loop_point_t prepared={sample.current_completed_us,sample.sequence,milli(result.measured.current_d_A),
        milli(result.measured.current_q_A),milli(input.reference_q_A),milli(result.modulation.limited_voltage_d_V),
        milli(result.modulation.limited_voltage_q_V),0u,0u,(uint16_t)result.modulation.is_voltage_limited,
        sample.encoder.raw_angle_count,0u,sample.raw_current_u_count,sample.raw_current_v_count};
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
    if (fabsf(result.measured.current_d_A)>1.2f || fabsf(result.measured.current_q_A)>1.2f
        || (elapsed>100000u && fabsf(result.measured.current_q_A-input.reference_q_A)>0.04f)) {
        unsigned why=fabsf(result.measured.current_d_A)>0.08f ? 7u : (fabsf(result.measured.current_q_A)>0.08f ? 8u : 9u);
        float detail=why==7u ? result.measured.current_d_A : (why==8u ? result.measured.current_q_A : result.measured.current_q_A-input.reference_q_A);
        current_loop_capture_trip(why,&sample,milli(detail));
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
        cost>200u ||
#endif
#if !BOARD_REF_CURRENT_LOOP
        computed-sample.current_completed_us>450u ||
#endif
        used>=TRACE_COUNT) {
        motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;
    }

#if BOARD_DQ_VECTOR_DIAGNOSTIC
    /* 四点标定：只取当前坐标与原始计数；不采用PI计算的电压或积分，不再提交三相CCR更新。
     * 动作内占空比由motor_runtime按样本时间逐点切换，记录latency0表示没有新的控制提交。 */
    mask=board_enter_critical();
    if (generation==mine && motor_runtime_current_sample_matches(mine,sample.sequence,sample.current_completed_us)) {
        uint16_t cal_duty=motor_runtime_calibration_duty(sample.current_completed_us-action.started_us);
        state=(current_control_state_t){0};pending_state=state;
        ref_state=next_ref_state;history_ok=next_history_ok;
        if(used<90u){shadow_points[used]=observer;}
        points[used++]=(loop_point_t){sample.current_completed_us,sample.sequence,observed_d,
            observed_q,0,0,0,(uint16_t)cost,0u,0u,sample.encoder.raw_angle_count,
            cal_duty,sample.raw_current_u_count,sample.raw_current_v_count};
        last_sequence=sample.sequence;last_sample_us=sample.current_completed_us;action_start=action.started_us;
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
    live_ref_state=ref_next;ref_candidate=record;
#endif
    pending_state=next;requested_sequence=sample.sequence;
#if BOARD_REF_CURRENT_LOOP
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
    } else { last_sequence=sample.sequence;last_sample_us=sample.current_completed_us;action_start=action.started_us; }
    board_leave_critical(mask);
#endif
}

/** 板层在预期自然UEV确认后持锁调用：此时才采纳临时积分和记录；提前写CCR不等于控制已生效。 */
bool current_loop_applied(uint32_t mine,uint32_t sequence,uint32_t event_us)
{
    if (!generation || generation!=mine || !inflight || sequence!=requested_sequence || used>=TRACE_COUNT
#if !BOARD_REF_CURRENT_LOOP
        || event_us-candidate_point.t<740u || event_us-candidate_point.t>810u
#endif
        ) { return false; }
    state=pending_state;candidate_point.latency=(uint16_t)(event_us-candidate_point.t);
    if (candidate_point.latency>maximum_latency) { maximum_latency=candidate_point.latency; }
#if BOARD_REF_CURRENT_LOOP
    ref_records[used]=ref_candidate;
#endif
    points[used++]=candidate_point;inflight=false;return true;
}

static uint16_t crc_byte(uint16_t crc,uint8_t byte)
{
    crc^=(uint16_t)byte<<8;
    for (unsigned i=0u;i<8u;++i) { crc=(uint16_t)((crc & 0x8000u) ? (crc<<1)^0x1021u : (uint32_t)crc<<1); }
    return crc;
}
static void word(uint32_t value)
{
    static const char hex[]="0123456789ABCDEF";
    for (unsigned j=0u;j<8u;++j) { line[line_length++]=hex[(value>>(28u-4u*j))&15u]; }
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
        memcpy(line,"P1D0,",5u);word(BOARD_DQ_VECTOR_DIAGNOSTIC && diag_trace_adc_phase()==250u ? 0x00040006u : BOARD_DQ_PROFILE_ID);word((uint32_t)BOARD_DQ_REFERENCE_MA);word(used);
        word(maximum_compute);word(maximum_latency);word(benchmark_step);word(benchmark_failed);word(action_start);
        word(offset.sum_u_count);word(offset.sum_v_count);word(calibration.zero_count);word(calibration.pole_pairs);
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
        loop_point_t point=points[exported];memcpy(line,"P1D1,",5u);word(exported);word(point.sequence);word(point.t);
        word((uint32_t)(int32_t)point.reference);word((uint32_t)(int32_t)point.id);word((uint32_t)(int32_t)point.iq);
        word((uint32_t)(int32_t)point.vd);word((uint32_t)(int32_t)point.vq);word(point.compute);word(point.latency);word(point.flags);
        word(point.angle);word(point.duty);word(point.raw_u);word(point.raw_v);
#if BOARD_REF_CURRENT_LOOP
        ref_record_t r=ref_records[exported];
        word(r.u);word(r.v);word(r.w);word((uint32_t)(int32_t)r.bias_u);word((uint32_t)(int32_t)r.bias_v);
        word((uint32_t)(int32_t)r.corr_u);word((uint32_t)(int32_t)r.corr_v);
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
        shadow_point_t s=exported<90u ? shadow_points[exported] : (shadow_point_t){UINT16_MAX,0,0,0,0};
        word(s.duty);word((uint32_t)(int32_t)s.ref_u);word((uint32_t)(int32_t)s.ref_v);
        word((uint32_t)(int32_t)s.candidate_u);word((uint32_t)(int32_t)s.candidate_v);
#endif
    }
    uint16_t crc=0xffffu;for (unsigned i=0u;i<line_length;++i) { crc=crc_byte(crc,(uint8_t)line[i]); }
    static const char hex[]="0123456789ABCDEF";
    for (unsigned j=0u;j<4u;++j) { line[line_length++]=hex[(crc>>(12u-4u*j))&15u]; }
    line[line_length++]='\r';line[line_length++]='\n';
    if (board_start_serial_write(line,line_length)) { if(sending_device){device_pending=false;} else if (sending_header) { header_pending=false; } else if (sending_trip) { trip_pending=false; } else { ++exported; }return true; }
    return false;
}
#endif
