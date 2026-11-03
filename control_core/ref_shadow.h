/** 阅读定位：动态REF模型：准备阶段用double/exp构造核，实时按ADC对应已生效UVW计算UV等效偏移(A)。名称保留shadow历史：当前REF模式实际从测量中扣除，固定61.5mA扣除已删除。10nF/12V等仍是名义参数，原始ADC保护独立。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** REF节点相对静态000平衡的电压增量。预计算中心对齐载波区间，
 * 输出仅含REF贡献。所有时间以us计，电阻以ohm计，C以F计。 */
#ifndef REF_SHADOW_H
#define REF_SHADOW_H
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    double rtop, rbottom, path_u, path_v, cref, bus_v;
    double volts_per_amp_u, volts_per_amp_v;
} ref_shadow_parameters_t;
typedef struct {
    float end_gain, end_bias, aperture_gain, aperture_bias;
    float amps_per_volt_u, amps_per_volt_v;
} ref_shadow_kernel_t;

/* 恒定极电压区段的精确一阶解，同时对电压在该段积分。 */
static inline double ref_segment(double value,double drive,double dt,double tau,double *integral)
{
    double decay=exp(-dt/tau);
    *integral+=drive*dt+(value-drive)*tau*(1.0-decay);
    return drive+(value-drive)*decay;
}

/* 一个极的上管仅在一个周期的两端导通。 */
static inline double ref_partial(double x,double duty,double drive,double begin,double end,double tau,double *area)
{
    double edges[3]={25.0*duty,50.0-25.0*duty,50.0};
    for(unsigned i=0;i<3;i++){
        double limit=fmin(end,edges[i]);
        if(limit>begin){ x=ref_segment(x,i==1 ? 0.0 : drive,limit-begin,tau,area);begin=limit; }
    }
    return x;
}

static inline double ref_from_zero(double duty,double drive,double time,double tau)
{
    double area=0,cycle=ref_partial(0,duty,drive,0,50,tau,&area);
    unsigned periods=(unsigned)(time/50.0);
    double gain=exp(-50.0/tau);
    double x=cycle*(1.0-exp(-50.0*periods/tau))/(1.0-gain);
    return ref_partial(x,duty,drive,0,time-50.0*periods,tau,&area);
}

/* 当前支持0.625us孔径完全落在本周期的所选相位；250us取下一周期起点。
 * W占空比只作接口值域检查，硬件没有第三条REF输入路径。 */
/** 准备阶段解析RC区间响应与采样孔径平均，输入UVW计数/相位us和电路参数，输出无状态核。double/exp不进入1kHz动作循环。 */
static inline bool ref_shadow_prepare(ref_shadow_kernel_t *k,ref_shadow_parameters_t p,
    uint16_t u,uint16_t v,uint16_t w,unsigned phase)
{
    if(!k || !isfinite(p.rtop) || !isfinite(p.rbottom) || !isfinite(p.path_u)
        || !isfinite(p.path_v) || !isfinite(p.volts_per_amp_u) || !isfinite(p.volts_per_amp_v)
        || !(p.rtop>0 && p.rbottom>0 && p.path_u>0 && p.path_v>0 && p.cref>0
        && p.bus_v>0 && p.volts_per_amp_u>0 && p.volts_per_amp_v>0)
        || u>1800 || v>1800 || w>1800 || (phase!=225 && phase!=250))return false;
    double g=1/p.rtop+1/p.rbottom+1/p.path_u+1/p.path_v;
    double tau=p.cref*1e6/g;
    if(!(tau>=0.001 && tau<=1e6 && isfinite(g) && isfinite(p.bus_v)))return false;
    double end=0,area=0,within=phase%50u;
    for(unsigned j=0;j<2;j++){
        double duty=(j?v:u)/1800.0,drive=p.bus_v/(g*(j?p.path_v:p.path_u));
        double x=ref_from_zero(duty,drive,phase,tau);
        (void)ref_partial(x,duty,drive,within,within+0.625,tau,&area);
        end+=ref_from_zero(duty,drive,1000.0,tau);
    }
    k->end_gain=(float)exp(-1000.0/tau);k->end_bias=(float)end;
    k->aperture_gain=(float)(exp(-(double)phase/tau)*tau*(1-exp(-0.625/tau))/0.625);
    k->aperture_bias=(float)(area/0.625);
    k->amps_per_volt_u=(float)(1/p.volts_per_amp_u);
    k->amps_per_volt_v=(float)(1/p.volts_per_amp_v);
    return isfinite(k->end_bias)&&isfinite(k->aperture_bias)&&isfinite(k->amps_per_volt_u)&&isfinite(k->amps_per_volt_v);
}

/* 有限域half-away量化：先截断再比较余数，避免float加0.5在半整数邻域二次舍入。
 * 有界饱和保证转换安全；控制计算不用该记录值。 */
static inline int16_t ref_round_i16(float x)
{
    if(!(x>=-32768.0f && x<=32767.0f))return x<0 ? INT16_MIN : INT16_MAX;
    int32_t n=(int32_t)x;
    float remainder=x-(float)n;
    if(remainder>=0.5f)++n;
    else if(remainder<=-0.5f)--n;
    return (int16_t)n;
}

static inline int16_t ref_shadow_record(float amps)
{ return ref_round_i16(amps*10000.0f); }

/* 诊断只观察电流，不求PI或SVPWM。整数电角计数回绕与p7/d+1候选一致。 */
static inline bool ref_shadow_observe(float u,float v,unsigned raw,unsigned zero,unsigned poles,float *d,float *q)
{
    if(!(u>=-0.2f && u<=0.2f && v>=-0.2f && v<=0.2f) || raw>16383u || zero>16383u || poles!=7u)return false;
    int32_t count=((int32_t)raw-(int32_t)zero)*(int32_t)poles;
    count%=16384;if(count<0)count+=16384;
    float theta=(float)count*0.000383495197f;
    float sn=sinf(theta),cs=cosf(theta),beta=(u+2.0f*v)*0.5773502692f;
    *d=u*cs+beta*sn;*q=-u*sn+beta*cs;
    return true;
}

/* 由已经生效的三路CCR与本次ADC孔径选定kernel，每1ms只需乘加。 */
/** 实时一步：旧REF状态预测到ADC孔径并换成UV偏移，再推进到本1ms区间末端。调用者负责连续周期和实际CCR身份；缺历史不能假装零状态继续。 */
static inline void ref_shadow_step(const ref_shadow_kernel_t *k,float *state,float *u_A,float *v_A)
{
    float at_aperture=k->aperture_gain * (*state)+k->aperture_bias;
    *u_A=at_aperture*k->amps_per_volt_u;*v_A=at_aperture*k->amps_per_volt_v;
    *state=k->end_gain * (*state)+k->end_bias;
}
#endif
