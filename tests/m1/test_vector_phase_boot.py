"""使用生产board_start_sampling函数核验同固件复位引脚选择及ADC首次使能顺序。"""
from pathlib import Path
import os,subprocess
root=Path(__file__).resolve().parents[2]
board=(root/'firmware/stm32f103/board/board_io.c').read_text(encoding='utf8')
production=board.split('bool board_start_sampling(void)',1)[1].split('\n}\n',1)[0]
out=root/'build/host_phase_boot';out.mkdir(parents=True,exist_ok=True)
fixture=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#define BOARD_DQ_VECTOR_DIAGNOSTIC 1
enum {TIM_CR1_CEN=1,TIM_CR1_DIR=16,TIM_BDTR_MOE=32768,GPIO_PIN_12=4096,TIM_EGR_UG=1,
      HAL_OK=0,ADC_SR_JEOC=4,ADC_SR_JSTRT=8,TIM_DIER_CC1IE=2};
struct Timer {unsigned CR1,CNT,EGR,SR,CCR2,BDTR,DIER;} a,b;
#define TIM1 (&a)
#define TIM2 (&b)
struct {unsigned IDR;} gpio;
#define GPIOA (&gpio)
struct {unsigned SR;} adc1,adc2;
#define ADC1 (&adc1)
#define ADC2 (&adc2)
static int hadc1,hadc2,order;
static unsigned phase,expected;
static void board_disable_output(void){a.BDTR=0;}
static uint16_t diag_trace_adc_phase(void){return expected;}
static void diag_trace_set_adc_phase(uint16_t x){assert(order==0);phase=x;}
static int HAL_ADCEx_InjectedStart(int *x){
 assert(x==&hadc2 && order==0 && phase==expected && b.CCR2==expected);
 assert(b.EGR==1 && !(b.CR1&1) && !(a.CR1&1) && !a.BDTR);order++;return 0;
}
static int HAL_ADCEx_InjectedStart_IT(int *x){assert(x==&hadc1 && order==1);order++;return 0;}
bool board_start_sampling(void)
'''+production+r'''
}
int main(void){
 /* 启动相位固定225us低电平窗；PA12不再参与复位准备。
  * 第二次手势切250us由motor_runtime_poll_button负责，不在本函数覆盖范围。 */
 for(unsigned side=0;side<2;side++){
 a=(struct Timer){0};b=(struct Timer){0};gpio.IDR=side ? 0 : 4096;
 expected=side ? 250 : 225;phase=0;order=0;assert(board_start_sampling());
 assert(phase==expected && b.CCR2==expected && order==2 && a.CR1==1 && b.CR1==1 && !a.BDTR);
 gpio.IDR=0; assert(!board_start_sampling());
 assert(phase==expected && order==2);
 }
}
'''
path=out/'phase_boot.c';path.write_text(fixture,encoding='utf8')
gcc=Path('D:/mingw64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(gcc.parent)+os.pathsep+env['PATH']
exe=out/'phase_boot.exe'
subprocess.run([str(gcc),'-std=c11','-Wall','-Wextra','-Werror',str(path),'-o',str(exe)],check=True,env=env)
subprocess.run([str(exe)],check=True,env=env)
print('PASS production boot phase: reset selection 225/250us, ADC armed only after preload, running re-start rejected')

# 同一生产选择函数，模拟毫秒计数和按键，command_poll必须持续服务。
main=(root/'firmware/stm32f103/Core/Src/main.c').read_text(encoding='utf8')
selection=main.split('static uint16_t select_adc_phase(void)',1)[1].split('\n}\n',1)[0]
settle=main.split('static void wait_adc_preparation(void)',1)[1].split('\n}\n',1)[0]
selection_fixture=r'''
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#define BOARD_FIRMWARE_VERSION "test"
#define GPIO_PIN_12 4096u
static struct {unsigned IDR;} gpio;
#define GPIOA (&gpio)
static unsigned tick,hold,polls,notice;
static unsigned HAL_GetTick(void){
 unsigned t=tick++;
 /* starts pressed, release 100ms, selected press at200ms, then release */
 gpio.IDR=(t<100u || (t>=200u && t<200u+hold)) ? 0u:4096u;
 return t;
}
static unsigned board_get_time_us(void){return tick*1000;}
static bool command_poll(unsigned us){(void)us;++polls;return false;}
static bool board_serial_is_busy(void){return false;}
static bool board_start_serial_write(const char*p,unsigned n){(void)p;(void)n;++notice;return true;}
static uint16_t select_adc_phase(void)
'''+selection+r'''
}
static void wait_adc_preparation(void)
'''+settle+r'''
}
int main(void){
 for(unsigned k=0;k<3;k++){
  tick=polls=notice=0;gpio.IDR=0;hold=k==0 ? 40u : (k==1 ? 799u:800u);
  assert(select_adc_phase()==(hold>=800u ? 250u:225u));
  assert(polls>hold && notice==1u);
  unsigned selected_at=tick;wait_adc_preparation();assert(tick-selected_at>=200u);
 }
}
'''
path=out/'phase_select.c';path.write_text(selection_fixture,encoding='utf8')
exe=out/'phase_select.exe'
subprocess.run([str(gcc),'-std=c11','-Wall','-Wextra','-Werror',str(path),'-o',str(exe)],check=True,env=env)
subprocess.run([str(exe)],check=True,env=env)
print('PASS production PA12 choice: initial press ignored, 40/799ms LOW, 800ms HIGH; foreground commands serviced')

assert main.index('diag_trace_set_adc_phase(select_adc_phase())') < main.index('wait_adc_preparation();') < main.index('motor_runtime_finish_boot(true)') < main.index('if (!board_start_sampling())')
print('PASS settling precedes boot sample deadline; first-frame limit unchanged')
