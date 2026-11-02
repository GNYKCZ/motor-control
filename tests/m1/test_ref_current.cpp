/** 独立25ns REF积分驱动真实ADC/runtime/PI；仅主机。 */
#include <cmath>
extern "C" {
#include "current_loop.h"
#include "current_control.h"
}
#include <initializer_list>
#define main inherited_gate_main
#include "test_pwm_gate.cpp"
#undef main
static bool control_pending;
extern "C" void board_request_current_irq(void){control_pending=true;}
#include "ref_control_irq.h"
static void run_current_irq(){if(control_pending){control_pending=false;PendSV_Handler();}}
struct RefAdc {uint32_t SR,JDR1;};static RefAdc ref_adc1,ref_adc2;
#define ADC1 (&ref_adc1)
#define ADC2 (&ref_adc2)
#define ADC_SR_JEOC 4u
#define ADC_SR_JSTRT 8u
#define GPIO_PIN_4 16u
#define sample_sequence sequence
static board_encoder_frame_t completed_encoder;
static unsigned sampling_phase_frames;static bool sampling_phase_failed;
static bool sampling_phase_is_valid(){return true;}
#include "ref_adc_irq.h"
#undef sample_sequence
static void adc_sample(uint16_t u=2027u,uint16_t v=2028u){
 completed_encoder={};completed_encoder.sequence=sequence+1u;completed_encoder.raw_angle_count=fixed_count;
 completed_encoder.read_started_us=now_us-50u;completed_encoder.read_completed_us=now_us-28u;completed_encoder.is_valid=true;
 ADC1->SR=ADC2->SR=ADC_SR_JEOC;ADC1->JDR1=u;ADC2->JDR1=v;ADC1_2_IRQHandler();
}
static void dq_arm(uint16_t angle=7453u,bool break_before_release=false)
{
    reset();fixed_angle=true;
    while (fixed_count!=angle) {
        unsigned delta=(unsigned)angle-fixed_count;fixed_count=(uint16_t)(fixed_count+(delta>16u ? 16u : delta));button_steps(false,1u);
    }
    for (unsigned i=0u;i<32u;++i) { run_current_irq(); }
    CHECK(current_loop_is_ready());
    button_steps(false,300u);CHECK(motor_runtime_restart_zero());button_steps(false,512u);
    button_steps(true,21u);
    if (break_before_release) { pwm_tim1.RCR.value=3u; } /* 启动在board_prepare_pulse校验阶段就被拒。 */
    button_steps(false,21u);
    if (!break_before_release) { CHECK(status().state==MOTOR_RUNTIME_STARTING); }
}
static void dq_prepare(uint16_t angle=7453u)
{
    dq_arm(angle);
    open_window();CHECK(status().state==MOTOR_RUNTIME_ACTIVE && enables==1u && early_enables==0u);
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    /* 四点标定从0%起步：启动预装与首个UEV有效值都是0%，三相同值无中间矢量。 */
    CHECK(active_ticks[0]==0u && active_ticks[1]==0u && active_ticks[2]==0u);
#else
    CHECK(active_ticks[0]==900u && active_ticks[1]==900u && active_ticks[2]==900u);
#endif
}
static unsigned test_adc_phase_us(void) {
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    return boot_phase_us;
#else
    return 225u;
#endif
}
static void dq_frame(uint32_t event,uint16_t u=2027u,uint16_t v=2028u,bool compute=true)
{
    now_us=event;natural_update();TIM1_UP_IRQHandler();now_us+=test_adc_phase_us()+2u;sample(true,u,v);
    if (compute) { run_current_irq(); }
}

extern "C" void __real_motor_runtime_poll_feedback(void);
static bool interrupt_main;
extern "C" void __wrap_motor_runtime_poll_feedback(void){
 if(interrupt_main){interrupt_main=false;adc_sample();CHECK(control_pending);run_current_irq();CHECK(!control_pending);}
 __real_motor_runtime_poll_feedback();
}
extern "C" bool __real_current_control_step_phase14(current_control_state_t*,current_control_config_t,current_control_input_t,unsigned,current_control_output_t*);
static uint32_t injected_core_us;static bool stop_during_core;
extern "C" bool __wrap_current_control_step_phase14(current_control_state_t *st,current_control_config_t c,current_control_input_t x,unsigned phase,current_control_output_t *y){
 bool ok=__real_current_control_step_phase14(st,c,x,phase,y);now_us+=injected_core_us;
 CHECK(!ok || (std::isfinite(st->integral_d_V) && std::isfinite(st->integral_q_V) && fabs(st->integral_d_V)<=2 && fabs(st->integral_q_V)<=2));
 if(stop_during_core){stop_during_core=false;motor_runtime_stop();}return ok;
}
int main(){ (void)&dq_frame;
 dq_prepare();motor_log_snapshot_t log;motor_action_t action;
 CHECK(motor_runtime_read_reply(&log,&action));
 double plant_d=0,plant_q=0;
 double ref=0;double g=2.0/10000.0+2.0/1020000.0,tau=1e-8/g*1e6;
 uint32_t start=action.started_us;bool different=false;
 for(unsigned frame=0;frame<250;frame++){
  uint32_t event=start+frame*1000u;
  if(frame){timer_tick(event-now_us);natural_update();TIM1_UP_IRQHandler();}
  unsigned u=active_ticks[0],v=active_ticks[1];different|=u!=v || u!=active_ticks[2];
  double measured=0,measured_u=0,measured_v=0;
  /* 独立锁转RL对象：实际生效CCR平均线电压；固定机械7453对应独立电角0。
   * 商家名义Rs5.5Ohm/Ld0.72mH/Lq0.9mH，不模拟负载或反电势。 */
  double vd=12.0*(2.0*u-v-active_ticks[2])/5400.0;
  double vq=12.0*((double)v-active_ticks[2])/(1800.0*sqrt(3.0));
  (void)vd;(void)vq;(void)plant_d;(void)plant_q;
  for(unsigned j=0;j<40000;j++){
   double pos=fmod((j+.5)*.025,50.0),cnt=std::fmin(pos,50-pos)*72;
   double drive=12.0*((cnt<u)/1020000.0+(cnt<v)/1020000.0)/g;
   double mid=ref+(drive-ref)*.0125/tau;
   if(j>=10000 && j<10025)measured+=mid/25;
   ref+=(drive-mid)*.025/tau;
#if BOARD_DQ_REFERENCE_MA==20
   const double step=2.5e-8;
   double md=plant_d+.5*step*(vd-5.5*plant_d)/.00072;
   double mq=plant_q+.5*step*(vq-5.5*plant_q)/.0009;
   if(j>=10000 && j<10025){measured_u+=md/25;measured_v+=(-.5*md+sqrt(3.0)*.5*mq)/25;}
   plant_d+=step*(vd-5.5*md)/.00072;plant_q+=step*(vq-5.5*mq)/.0009;
#endif
  }
  timer_tick(252u);adc_sample((uint16_t)std::lround(2027+(measured+measured_u)/.0008056640625),(uint16_t)std::lround(2028+(measured+measured_v)/.0008056640625));
  run_current_irq();motor_runtime_poll_feedback();
  CHECK(status().state==MOTOR_RUNTIME_ACTIVE);
 }
 timer_tick(start+250000u-now_us);natural_update();TIM1_UP_IRQHandler();
 timer_tick(252u);adc_sample(2027,2028);CHECK(status().state!=MOTOR_RUNTIME_ACTIVE);
 (void)different;check_closed();
 capture_flow=true;flow_count=0;while(current_loop_report_poll()){}capture_flow=false;
 for(unsigned i=0;i<flow_count;i++)std::fputs(flow_lines[i],stdout);
#if BOARD_DQ_REFERENCE_MA==20
 CHECK(different);puts("PASS REF +20mA: independent locked-rotor RL and REF plant, 250ms, unequal actual CCR");return 0;
#endif
 dq_prepare();CHECK(motor_runtime_read_reply(&log,&action));
 uint32_t e=action.started_us;
 for(unsigned j=0;j<30;j++){
  if(j){timer_tick(e+j*1000u-now_us);natural_update();TIM1_UP_IRQHandler();}
  uint16_t before_u=active_ticks[0],before_v=active_ticks[1],before_w=active_ticks[2];
  timer_tick(252u);adc_sample(2110u,2098u);run_current_irq();motor_runtime_poll_feedback();CHECK(status().state==MOTOR_RUNTIME_ACTIVE);
  CHECK(before_u==active_ticks[0] && before_v==active_ticks[1] && before_w==active_ticks[2]); /* 未过UEV，预装不生效。 */
 }
 timer_tick(e+30000u-now_us);natural_update();TIM1_UP_IRQHandler();
 CHECK(active_ticks[0]!=active_ticks[1] || active_ticks[1]!=active_ticks[2]);
 motor_runtime_stop();check_closed();
 dq_prepare();CHECK(motor_runtime_read_reply(&log,&action));
 timer_tick(252u);adc_sample(2100,2100);injected_core_us=201u;run_current_irq();injected_core_us=0u;
 CHECK(status().state==MOTOR_RUNTIME_ACTIVE); /* 201us本身不再拒绝；此时距UEV453us，仍可按500us期限提交。 */
 motor_runtime_stop();check_closed();
 dq_prepare();timer_tick(252u);adc_sample(2100,2100);injected_core_us=451u;run_current_irq();injected_core_us=0u;
 CHECK(status().state==MOTOR_RUNTIME_ACTIVE);motor_runtime_stop();check_closed();
 dq_prepare();CHECK(motor_runtime_read_reply(&log,&action));
 timer_tick(252u);adc_sample(2027,2028);
 /* 同一采样周期内601us仍可提交；下一UEV才生效。 */
 timer_tick(349u);run_current_irq();CHECK(status().state==MOTOR_RUNTIME_ACTIVE);motor_runtime_stop();check_closed();
 dq_prepare();timer_tick(252u);adc_sample();timer_tick(748u);natural_update();
 run_current_irq();CHECK(status().state==MOTOR_RUNTIME_FAULT);check_closed();
 capture_flow=true;flow_count=0;while(current_loop_report_poll()){}capture_flow=false;CHECK(count_flow("P1K1,")==1u);
 for(unsigned k=0;k<flow_count;k++)if(!std::strncmp(flow_lines[k],"P1K1,",5u)){
  CHECK(!std::strncmp(flow_lines[k],"P1K1,00040007,00000008,",23u));std::fputs(flow_lines[k],stderr);
 }
 dq_prepare();timer_tick(252u);adc_sample();ccr_write_delay=21u;run_current_irq();ccr_write_delay=0u;
 CHECK(status().state==MOTOR_RUNTIME_ACTIVE);motor_runtime_stop();check_closed(); /* 21us不再是人工停机线。 */
 dq_prepare();timer_tick(252u);adc_sample();injected_core_us=451u;run_current_irq();injected_core_us=0u;
 CHECK(status().state==MOTOR_RUNTIME_ACTIVE);motor_runtime_stop();check_closed(); /* 原450us亦不再拒绝同周期样本。 */
 dq_prepare();timer_tick(252u);interrupt_main=true;motor_runtime_poll_feedback();
 CHECK(status().state==MOTOR_RUNTIME_ACTIVE && !control_pending);motor_runtime_stop();check_closed();
 dq_prepare();timer_tick(252u);adc_sample();stop_during_core=true;run_current_irq();CHECK(status().state!=MOTOR_RUNTIME_ACTIVE);check_closed();
 dq_prepare();timer_tick(252u);adc_sample();run_current_irq();timer_tick(3001u);
 CHECK(status().state==MOTOR_RUNTIME_FAULT && (status().fault_flags&MOTOR_FAULT_SAMPLE));check_closed();
 dq_prepare();timer_tick(252u);adc_sample();ccr_cross_update=true;run_current_irq();
 CHECK(status().state==MOTOR_RUNTIME_FAULT);check_closed();
 capture_flow=true;flow_count=0;while(current_loop_report_poll()){}capture_flow=false;
 for(unsigned k=0;k<flow_count;k++)if(!std::strncmp(flow_lines[k],"P1K1,",5u)){
  CHECK(!std::strncmp(flow_lines[k],"P1K1,00040007,0000000B,",23u));std::fputs(flow_lines[k],stderr);
 }
 reset();capture_flow=true;flow_count=0;while(current_loop_report_poll()){}capture_flow=false;CHECK(count_flow("P1K1,")==0u);
 puts("PASS REF zero loop: independent 25ns REF injection, unequal UVW, 250ms deadline");
}
