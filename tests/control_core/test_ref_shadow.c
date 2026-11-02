/** 独立25ns中点积分；不使用待测区段解析解，不注入绕组电流。 */
#include "ref_shadow.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    /* 每个半整数边界及两侧相邻float；oracle用原lroundf。 */
    for(int n=-32000;n<32000;n++){
        float a=((float)n+0.5f)/10000.0f;
        float values[]={a,nextafterf(a,-INFINITY),nextafterf(a,INFINITY)};
        for(unsigned j=0;j<3;j++)assert(ref_shadow_record(values[j])==lroundf(values[j]*10000.0f));
        float half=(float)n+0.5f;
        float exact[]={half,nextafterf(half,-INFINITY),nextafterf(half,INFINITY)};
        for(unsigned j=0;j<3;j++)assert(ref_round_i16(exact[j])==lround((double)exact[j]));
    }
    assert(ref_round_i16(NAN)==INT16_MAX && ref_round_i16(INFINITY)==INT16_MAX && ref_round_i16(-INFINITY)==INT16_MIN);
    for(unsigned raw=0;raw<16384;raw++){
        for(int j=-2;j<=2;j++){
            float u=j*0.08f,v=(2-j)*0.04f,d=0,q=0;
            assert(ref_shadow_observe(u,v,raw,7453,7,&d,&q));
            double theta=((int)raw-7453)*7*6.2831853071795864769/16384.0;
            double beta=(u+2.0*v)/sqrt(3.0);
            assert(fabs(d-(u*cos(theta)+beta*sin(theta)))<2e-6);
            assert(fabs(q-(-u*sin(theta)+beta*cos(theta)))<2e-6);
        }
    }
    {float d,q;assert(!ref_shadow_observe(NAN,0,0,0,7,&d,&q));assert(!ref_shadow_observe(0,0,16384,0,7,&d,&q));}
    const double capacitances[]={1e-9,1e-8,1e-6};
    for(unsigned cap=0;cap<3;cap++)for(unsigned phase=225;phase<=250;phase+=25){
        ref_shadow_parameters_t p={10000,10000,1020000,1020000,capacitances[cap],12,1,0.97};
        double g=1/p.rtop+1/p.rbottom+1/p.path_u+1/p.path_v;
        double tau=p.cref/g*1e6,oracle=0;
        float state=0;
        unsigned uu[]={0,540,1260,0,900},vv[]={0,1260,540,0,900};
        for(unsigned frame=0;frame<5;frame++){
            ref_shadow_kernel_t k={0};
            assert(ref_shadow_prepare(&k,p,uu[frame],vv[frame],frame*170,phase));
            float u,v;ref_shadow_step(&k,&state,&u,&v);
            double aperture=0;
            for(unsigned i=0;i<40000;i++){
                double pos=fmod((i+0.5)*0.025,50.0);
                double cnt=fmin(pos,50-pos)*72;
                double drive=p.bus_v*((cnt<uu[frame])/p.path_u+(cnt<vv[frame])/p.path_v)/g;
                double mid=oracle+(drive-oracle)*0.0125/tau;
                if(i>=phase*40 && i<phase*40+25)aperture+=mid/25;
                oracle+=(drive-mid)*0.025/tau;
            }
            assert(fabs(state-oracle)<1e-5 && fabs(u-aperture)<1e-5 && fabs(v-aperture/.97)<1e-5);
        }
    }
    puts("PASS REF KCL independent 25ns integration: both apertures, asymmetric UV, W invariant, baseline and capacitor memory");
}
