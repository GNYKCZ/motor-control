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
static void dq_arm(uint16_t angle=7453u,bool break_before_release=false)
{
    reset();fixed_angle=true;
    while (fixed_count!=angle) {
        unsigned delta=(unsigned)angle-fixed_count;fixed_count=(uint16_t)(fixed_count+(delta>16u ? 16u : delta));button_steps(false,1u);
    }
    for (unsigned i=0u;i<32u;++i) { current_loop_poll(); }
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
    if (compute) { current_loop_poll(); }
}

extern "C" void __real_motor_runtime_poll_feedback(void);
extern "C" void __wrap_motor_runtime_poll_feedback(void){__real_motor_runtime_poll_feedback();}
extern "C" bool __real_current_control_step_phase14(current_control_state_t*,current_control_config_t,current_control_input_t,unsigned,current_control_output_t*);
static uint32_t injected_core_us;
extern "C" bool __wrap_current_control_step_phase14(current_control_state_t *st,current_control_config_t c,current_control_input_t x,unsigned phase,current_control_output_t *y){
 bool ok=__real_current_control_step_phase14(st,c,x,phase,y);now_us+=injected_core_us;return ok;
}
int main(){ (void)&dq_frame;
 dq_prepare();motor_log_snapshot_t log;motor_action_t action;
 CHECK(motor_runtime_read_reply(&log,&action));
 double ref=0;double g=2.0/10000.0+2.0/1020000.0,tau=1e-8/g*1e6;
 uint32_t start=action.started_us;bool different=false;
 for(unsigned frame=0;frame<250;frame++){
  uint32_t event=start+frame*1000u;
  if(frame){timer_tick(event-now_us);natural_update();TIM1_UP_IRQHandler();}
  unsigned u=active_ticks[0],v=active_ticks[1];different|=u!=v || u!=active_ticks[2];
  double measured=0;
  for(unsigned j=0;j<40000;j++){
   double pos=fmod((j+.5)*.025,50.0),cnt=std::fmin(pos,50-pos)*72;
   double drive=12.0*((cnt<u)/1020000.0+(cnt<v)/1020000.0)/g;
   double mid=ref+(drive-ref)*.0125/tau;
   if(j>=10000 && j<10025)measured+=mid/25;
   ref+=(drive-mid)*.025/tau;
  }
  timer_tick(252u);sample(true,(uint16_t)std::lround(2027+measured/.0008056640625),(uint16_t)std::lround(2028+measured/.0008056640625));
  current_loop_poll();
  CHECK(status().state==MOTOR_RUNTIME_ACTIVE);
 }
 timer_tick(start+250000u-now_us);natural_update();TIM1_UP_IRQHandler();
 timer_tick(252u);sample(true,2027,2028);CHECK(status().state!=MOTOR_RUNTIME_ACTIVE);
 (void)different;check_closed();
 capture_flow=true;flow_count=0;while(current_loop_report_poll()){}capture_flow=false;
 for(unsigned i=0;i<flow_count;i++)std::fputs(flow_lines[i],stdout);
 dq_prepare();CHECK(motor_runtime_read_reply(&log,&action));
 uint32_t e=action.started_us;
 for(unsigned j=0;j<30;j++){
  if(j){timer_tick(e+j*1000u-now_us);natural_update();TIM1_UP_IRQHandler();}
  uint16_t before_u=active_ticks[0],before_v=active_ticks[1],before_w=active_ticks[2];
  timer_tick(252u);sample(true,2110u,2098u);current_loop_poll();CHECK(status().state==MOTOR_RUNTIME_ACTIVE);
  CHECK(before_u==active_ticks[0] && before_v==active_ticks[1] && before_w==active_ticks[2]); /* 未过UEV，预装不生效。 */
 }
 timer_tick(e+30000u-now_us);natural_update();TIM1_UP_IRQHandler();
 CHECK(active_ticks[0]!=active_ticks[1] || active_ticks[1]!=active_ticks[2]);
 motor_runtime_stop();check_closed();
 dq_prepare();CHECK(motor_runtime_read_reply(&log,&action));
 timer_tick(252u);sample(true,2100,2100);injected_core_us=201u;current_loop_poll();injected_core_us=0u;
 CHECK(status().state==MOTOR_RUNTIME_ACTIVE); /* 201us本身不再拒绝；此时距UEV453us，仍可按500us期限提交。 */
 motor_runtime_stop();check_closed();
 dq_prepare();timer_tick(252u);sample(true,2100,2100);injected_core_us=451u;current_loop_poll();injected_core_us=0u;
 CHECK(status().state==MOTOR_RUNTIME_FAULT);check_closed(); /* 真实源年龄450us门限保持。 */
 dq_prepare();CHECK(motor_runtime_read_reply(&log,&action));
 timer_tick(252u);sample(true,2027,2028);
 /* 真实board_submit在自然UEV后501us拒绝，不能靠compute记录掩盖迟到。 */
 mask=1u;uint32_t active_generation=0u;for(uint32_t k=1u;k<100u;k++)if(motor_runtime_current_is_active(k))active_generation=k;
 CHECK(active_generation!=0u);
 motor_log_snapshot_t snap;CHECK(motor_runtime_read_reply(&snap,&action));CHECK(motor_runtime_current_sample_matches(active_generation,snap.sequence,snap.completed_us));
 mask=0u;timer_tick(249u);mask=1u;
 CHECK(!board_submit_current(board_pwm_ticks_t{900u,900u,900u,144u},active_generation,snap.sequence,snap.completed_us));
 mask=0u;check_closed();
 motor_runtime_stop();current_loop_abort();current_loop_device_failure(99u,99u,99u,99u); /* abort和后续失败都不能覆盖首次。 */
 capture_flow=true;flow_count=0;while(current_loop_report_poll()){}capture_flow=false;
 CHECK(count_flow("P1K1,")==1u);
 for(unsigned k=0;k<flow_count;k++)if(!std::strncmp(flow_lines[k],"P1K1,",5u)){
  CHECK(!std::strncmp(flow_lines[k],"P1K1,00040007,00000006,",23u));std::fputs(flow_lines[k],stderr);
 }
 CHECK(!current_loop_report_poll());
 dq_prepare();timer_tick(252u);sample(true,2027,2028);ccr_write_delay=21u;current_loop_poll();ccr_write_delay=0u;
 CHECK(status().state==MOTOR_RUNTIME_FAULT);check_closed();
 capture_flow=true;flow_count=0;while(current_loop_report_poll()){}capture_flow=false;
 CHECK(count_flow("P1K1,")==1u);
 for(unsigned k=0;k<flow_count;k++)if(!std::strncmp(flow_lines[k],"P1K1,",5u)){
  CHECK(!std::strncmp(flow_lines[k],"P1K1,00040007,0000000C,",23u));std::fputs(flow_lines[k],stderr);
 }
 reset();capture_flow=true;flow_count=0;while(current_loop_report_poll()){}capture_flow=false;CHECK(count_flow("P1K1,")==0u);
 puts("PASS REF zero loop: independent 25ns REF injection, unequal UVW, 250ms deadline");
}
