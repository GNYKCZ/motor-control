/** 单精度有界入口对通用double核心的独立数值对照；不使用硬件。 */
#include "current_control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL bounded %d: %s\n",__LINE__,#x);exit(1); } } while(0)
static void near(float a,float b,float tolerance) { CHECK(isfinite(a) && isfinite(b) && fabsf(a-b)<=tolerance); }
static void check_phase(current_control_state_t before,current_control_config_t c,current_control_input_t x,unsigned phase){
 current_control_state_t a=before,b=before;current_control_output_t ya,yb;
 CHECK(current_control_step(&a,c,x,&ya));CHECK(current_control_step_phase14(&b,c,x,phase,&yb));
 near(ya.measured.current_d_A,yb.measured.current_d_A,.000003f);near(ya.measured.current_q_A,yb.measured.current_q_A,.000003f);
 near(ya.modulation.duty_u,yb.modulation.duty_u,.000002f);near(ya.modulation.duty_v,yb.modulation.duty_v,.000002f);near(ya.modulation.duty_w,yb.modulation.duty_w,.000002f);
 near(ya.modulation.limited_voltage_d_V,yb.modulation.limited_voltage_d_V,.000005f);near(ya.modulation.limited_voltage_q_V,yb.modulation.limited_voltage_q_V,.000005f);
 near(a.integral_d_V,b.integral_d_V,.00001f);near(a.integral_q_V,b.integral_q_V,.00001f);
}

#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 3
static void check_wide_range(void)
{
    const current_control_config_t config = {{.5f,150,200},{.5f,150,200},.8f,.721687836f,.00099f,.00101f};
    for (unsigned phase = 0; phase < 16384u; ++phase) {
        current_control_state_t state = {0,5.0f};
        const current_control_input_t input = {0,0,0,0,.9f,12,.001f};
        current_control_output_t output;
        CHECK(current_control_step_phase14(&state,config,input,phase,&output));
        CHECK(output.is_reference_limited && output.modulation.is_voltage_limited);
        near(output.limited_reference_q_A,.8f,.000001f);
        near(output.modulation.limited_voltage_q_V,5.0f,.00001f);
        const float duties[] = {output.modulation.duty_u,output.modulation.duty_v,output.modulation.duty_w};
        for (unsigned i = 0; i < 3; ++i) {
            const long ticks = lroundf(duties[i]*1800.0f);
            CHECK(ticks >= 250 && ticks <= 1550);
        }
    }
    /* 独立锁转 RL 解析模型。用实际量化的占空比还原 q 电压。 */
    for (int sign = -1; sign <= 1; sign += 2) {
        current_control_state_t state = {0};
        double current = 0.0;
        for (unsigned i = 0; i < 1000; ++i) {
            const float reference = sign*fminf(.8f,i*.0015f);
            const current_control_input_t input = {0,(float)(current*sqrt(3.0)/2.0),0,0,reference,12,.001f};
            current_control_output_t output;
            CHECK(current_control_step_phase14(&state,config,input,0u,&output));
            const long line_ticks = lroundf(output.modulation.duty_v*1800.0f)-lroundf(output.modulation.duty_w*1800.0f);
            const double steady = line_ticks*12.0/(1800.0*sqrt(3.0)*5.5);
            current = steady+(current-steady)*exp(-5.5*.001/.0009);
            CHECK(fabs(current) < .84);
        }
        near((float)current,sign*.8f,.003f);
    }
    puts("PASS 0.8 A both directions, 5 V radial clamp and all-angle PWM 250..1550");
}
#endif

int main(void) {
 current_control_config_t c={{.5f,150,200},{.5f,150,200},.04f,.0577350269f,.00099f,.00101f};
 const float currents[]={-.15f,-.08f,0,.08f,.15f};unsigned count=0;
 for(unsigned angle=0;angle<16384;angle+=17) for(unsigned u=0;u<5;u++) for(unsigned v=0;v<5;v++)
 for(unsigned s=0;s<4;s++) for(int q=-1;q<=1;q++) {
  current_control_state_t a={(s&1)?1.0f:0.0f,(s&2)?-1.0f:0.0f},b=a;
  current_control_input_t x={currents[u],currents[v],(float)angle*.000383495197f,0,q*.04f,12,.001f};
  current_control_output_t ya,yb;
  CHECK(current_control_step(&a,c,x,&ya));CHECK(current_control_step_bounded(&b,c,x,&yb));
  check_phase((current_control_state_t){(s&1)?1.0f:0.0f,(s&2)?-1.0f:0.0f},c,x,angle);
  near(ya.measured.current_d_A,yb.measured.current_d_A,0.000003f);near(ya.measured.current_q_A,yb.measured.current_q_A,0.000003f);
  near(ya.modulation.duty_u,yb.modulation.duty_u,.000002f);near(ya.modulation.duty_v,yb.modulation.duty_v,.000002f);near(ya.modulation.duty_w,yb.modulation.duty_w,.000002f);
  near(ya.modulation.limited_voltage_d_V,yb.modulation.limited_voltage_d_V,.000005f);near(ya.modulation.limited_voltage_q_V,yb.modulation.limited_voltage_q_V,.000005f);
  near(a.integral_d_V,b.integral_d_V,.00001f);near(a.integral_q_V,b.integral_q_V,.00001f);++count;
 }
 /* 每个14bit角，确定性伪随机UV及限幅/积分边界，oracle使用独立double三角。 */
 unsigned seed=0x19a2u;
 for(unsigned angle=0;angle<16384u;angle++)for(unsigned boundary=0;boundary<4u;boundary++){
  seed=seed*1664525u+1013904223u;float u=((float)(seed&65535u)/65535.0f-.5f)*.4f;
  seed=seed*1664525u+1013904223u;float v=((float)(seed&65535u)/65535.0f-.5f)*.4f;
  current_control_state_t state={boundary&1u ? .4f : -.02f,boundary&2u ? -.4f : .02f};
  current_control_input_t x={u,v,(float)angle*.000383495197f,0,.04f,12,.001f};check_phase(state,c,x,angle);
 }
 /* 各配置字段的NaN拒绝及状态事务；不是只验证正常数值。 */
 for(unsigned field=0;field<10;field++) {
  current_control_config_t bad=c;float *fields[]={&bad.d.kp_V_per_A,&bad.d.ki_V_per_A_s,&bad.d.tracking_gain_per_s,
   &bad.q.kp_V_per_A,&bad.q.ki_V_per_A_s,&bad.q.tracking_gain_per_s,&bad.reference_limit_A,&bad.modulation_limit,&bad.minimum_dt_s,&bad.maximum_dt_s};
  *fields[field]=NAN;current_control_state_t a={.1f,-.1f},before=a;current_control_output_t y;
  current_control_input_t x={0,0,0,0,0,12,.001f};CHECK(!current_control_step_bounded(&a,bad,x,&y));
  CHECK(!y.is_valid && !memcmp(&a,&before,sizeof(a)));
  CHECK(!current_control_step_phase14(&a,bad,x,0u,&y));CHECK(!y.is_valid && !memcmp(&a,&before,sizeof(a)));
 }
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 3
 check_wide_range();
 current_control_state_t large={6,0},saved=large;
#else
 current_control_state_t large={2,0},saved=large;
#endif
 current_control_output_t rejected;
 current_control_config_t more=c;more.d.ki_V_per_A_s=500;more.d.tracking_gain_per_s=0;more.maximum_dt_s=.002f;
 current_control_input_t impulse={-.2f,0,0,0,0,12,.002f};
 CHECK(!current_control_step_bounded(&large,more,impulse,&rejected));CHECK(!memcmp(&large,&saved,sizeof(large)) && !rejected.is_valid);
 CHECK(!current_control_step_phase14(&large,more,impulse,0u,&rejected));CHECK(!memcmp(&large,&saved,sizeof(large)) && !rejected.is_valid);
 {current_control_state_t a={0},before=a;current_control_output_t y;current_control_input_t x={0,0,0,0,0,12,.001f};
 CHECK(!current_control_step_phase14(&a,c,x,16384u,&y));CHECK(!y.is_valid && !memcmp(&a,&before,sizeof(a)));}
 const float invalid[]={NAN,INFINITY,-INFINITY,7.0f};
 for(unsigned i=0;i<4;i++) {
  current_control_state_t a={.1f,-.1f},before=a;current_control_output_t y;
  current_control_input_t x={invalid[i],0,0,0,0,12,.001f};
  CHECK(!current_control_step_bounded(&a,c,x,&y));CHECK(!y.is_valid && !memcmp(&a,&before,sizeof(a)));
  CHECK(!current_control_step_phase14(&a,c,x,0u,&y));CHECK(!y.is_valid && !memcmp(&a,&before,sizeof(a)));
 }
 for(unsigned field=0;field<9u;field++)for(unsigned k=0;k<3u;k++){
  current_control_state_t a={.1f,-.1f},before=a;current_control_output_t y;current_control_input_t x={0,0,0,0,0,12,.001f};
  float *fields[]={&x.current_u_A,&x.current_v_A,&x.electrical_angle_rad,&x.reference_d_A,&x.reference_q_A,&x.bus_voltage_V,&x.dt_s,&a.integral_d_V,&a.integral_q_V};
  *fields[field]=invalid[k];before=a;
  CHECK(!current_control_step_phase14(&a,c,x,0u,&y));CHECK(!y.is_valid && !memcmp(&a,&before,sizeof(a)));
 }
 printf("PASS bounded: %u double-oracle cases plus phase14 full-angle/random-boundary cases; current/duty/voltage/integral tolerances; invalid rollback\n",count);
 return 0;
}
