"""真实前台电流环/寄存器/生命周期集成；只运行主机，不访问串口或硬件。"""
from pathlib import Path
from dq_report import reports,parse,parse_trace,trace_reports,parse_device
from sensor_capture import parse_line
import subprocess,os,json,hashlib,re,sys,binascii
r=Path(__file__).resolve().parents[1];fw=r/'firmware/stm32f103';out=r/'build/ref_current_host';out.mkdir(parents=True,exist_ok=True)
gcc=Path('D:/mingw64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(gcc.parent)+os.pathsep+env.get('PATH','')
model=r/'tests/m1/pwm_model';inc=[flag for p in (out,model,fw/'board',fw/'app',r/'control_core') for flag in ('-I',str(p))]
flags=['-O2','-g','-Wall','-Wextra','-Werror','-pedantic',*inc,'-DBOARD_DQ_CURRENT_LOOP=1','-DBOARD_ALIGNMENT_MODE=2']
sources=[fw/p for p in ('app/motor_runtime.c','app/command.c','app/current_loop.c','app/diag_trace.c','board/sample_frame.c')]+[r/'control_core'/p for p in ('feedback.c','sensor_input.c','current_control.c','foc_math.c')]
def loop_header(source):
 body=source.split('/* USER CODE BEGIN 3 */',1)[1].split('/* USER CODE END 3 */',1)[0]
 body=body.rsplit('}',1)[0] # USER3包含while的右括号，提取单轮主体。
 return 'static void production_poll_iteration(void) {\n'+body+'\n}\n'
board_source=(fw/'board/board_io.c').read_text(encoding='utf8')
assert 'HAL_NVIC_SetPriority(PendSV_IRQn,2u,0u)' in board_source
main_source=(fw/'Core/Src/main.c').read_text(encoding='utf8')
assert '#if BOARD_DQ_CURRENT_LOOP && !BOARD_REF_CURRENT_LOOP\n    current_loop_poll();' in main_source
a=board_source.index('void PendSV_Handler(void)');b=board_source.index('\n',a)
(out/'ref_control_irq.h').write_text(board_source[a:b]+'\n',encoding='utf8')
a=board_source.index('void ADC1_2_IRQHandler(void)');b=board_source.index('/** TIM2 每个',a)
(out/'ref_adc_irq.h').write_text(board_source[a:b],encoding='utf8')
(out/'dq_production_loop.h').write_text(loop_header((fw/'Core/Src/main.c').read_text(encoding='utf-8')),encoding='utf-8')
# 计时覆盖契约：真实生产函数里快照量化、dq检查和代次检查均必须早于末次cost读取。
production=(fw/'app/current_loop.c').read_text(encoding='utf-8')
assert production.index('loop_point_t prepared=') < production.index('uint32_t computed=')
assert production.index('elapsed>100000u') < production.index('uint32_t computed=')
assert production.index('bool still_current=') < production.index('uint32_t computed=')
assert production.index('loop_point_t prepared=') < production.index('mask=board_enter_critical();',production.index('loop_point_t prepared='))
steps=[]
inputs=[r/'tests/m1/test_ref_current.cpp',*sources,fw/'board/board_pwm.c',fw/'Core/Src/main.c',fw/'Core/Src/tim.c',fw/'m1_sampling.ioc',fw/'project_sources.json',r/'docs/dq_current_loop.md',r/'docs/pi_kp_comparison.md',r/'tests/m1/test_pwm_gate.cpp',r/'tests/m1/test_dq_current.cpp',r/'tests/control_core/test_current_control_bounded.c',Path(__file__),r/'tools/dq_report.py',r/'tools/sensor_capture.py']
inputs+=list((fw/'app').glob('*.h'))+list((fw/'board').glob('*.h'))+list((r/'control_core').glob('*.h'))+list(model.glob('*.h'))
inputs.append(r/"tests/control_core/test_ref_shadow.c")
inputs.append(fw/'board/board_io.c')
hashes={p.relative_to(r).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}
head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=r,text=True).strip()
evidence=dict(scope='REF compensated zero/+20mA q-reference loop host only',head=head,input_sha256=hashes,result='IN PROGRESS',hardware='NOT RUN',steps=steps)
previous=out/'evidence.json'
if previous.exists():
 old=json.loads(previous.read_text())
 if old.get('result')!='PASS':
  from datetime import datetime
  (out/('failed_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')).write_bytes(previous.read_bytes())

def run(cmd):
 p=subprocess.run(list(map(str,cmd)),cwd=r,env=env,capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=90);steps.append(dict(command=list(map(str,cmd)),returncode=p.returncode,output=p.stdout+p.stderr));evidence['result']='FAIL' if p.returncode else 'IN PROGRESS';previous.write_text(json.dumps(evidence,indent=2)+'\n')
 if p.returncode:print((p.stdout+p.stderr)[-2000:]);raise RuntimeError('DQ integration failed')
 return p.stdout+p.stderr
# 直接编译生产ADC双JEOC拒绝前缀；不复制其判定，不模拟完整ADC/DMA时序。
adc_source=(fw/'board/board_io.c').read_text(encoding='utf8')
a=adc_source.index('void ADC1_2_IRQHandler(void)');b=adc_source.index('#if BOARD_DQ_VECTOR_DIAGNOSTIC',a)
adc_prefix=adc_source[a:b]+'(void)completed_us;}\n'
adc_test=out/'adc_device.c'
adc_test.write_text("""#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#define BOARD_DQ_CURRENT_LOOP 1
#define ADC_SR_JEOC 4u
#define ADC_SR_JSTRT 8u
#define MOTOR_FAULT_DEVICE 4u
struct A {uint32_t SR;};static struct A a,b;
#define ADC1 (&a)
#define ADC2 (&b)
static unsigned disabled,reason,fault;
static uint32_t board_get_time_us(void){return 55u;}
static void board_disable_output(void){disabled=1;}
static void current_loop_device_failure(unsigned r,uint32_t s,uint32_t t,uint32_t d){assert(disabled);reason=r;(void)s;(void)t;(void)d;}
static void motor_runtime_latch_fault(unsigned f){fault=f;}
"""+adc_prefix+"""int main(void){a.SR=4;b.SR=0;ADC1_2_IRQHandler();assert(disabled && reason==34 && fault==4);}
""",encoding='utf8')
adc_exe=out/'adc_device.exe';run([gcc,'-std=c11','-Wall','-Wextra','-Werror',adc_test,'-o',adc_exe]);run([adc_exe])
# 原UEV快照helper失败子因：真实代码，独立模拟前后读数，不扩大helper有效域。
a=adc_source.index('static uint32_t update_reject_detail;');b=adc_source.index('/** TIM2 比较事件',a)
update_func=adc_source[a:b]
update_test=out/'update_device.cpp'
update_test.write_text("""#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <assert.h>
#define BOARD_REF_CURRENT_LOOP 1
static unsigned ri,ti;static uint32_t times[2],counts[2];
struct C {operator uint32_t(){return counts[ri++];}};
struct T {C CNT;}timer;
#define TIM2 (&timer)
static uint32_t board_get_time_us_locked(){return times[ti++];}
"""+update_func+"""int main(){uint32_t event;
 for(unsigned mode=0;mode<4;mode++){
 ri=ti=0;times[0]=1000;times[1]=mode==1?1003:1001;counts[0]=250;counts[1]=mode==2?249:(mode==3?1000:250);
 assert(board_get_update_time_us(&event)==(mode==0));
 if(mode)assert(board_update_reject_detail()==(mode<<24|counts[1]));else assert(event==750);
 }}
""",encoding='utf8')
update_exe=out/'update_device.exe';run([gcc.parent/'g++.exe','-std=c++11','-Wall','-Wextra','-Werror',update_test,'-o',update_exe]);run([update_exe])
# 编译期scope：REF只接受0/+20，legacy仍只0/+/-40；ARM默认Q20但DQ0不得误入REF。
configuration=out/'ref_config.c';configuration.write_text('#include "board_config.h"\n',encoding='utf8')
for d in (0,20,40,-20):
 command=[gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-DBOARD_DQ_CURRENT_LOOP=1','-DBOARD_REF_CURRENT_LOOP=1','-DBOARD_DQ_REFERENCE_MA='+str(d),configuration]
 p=subprocess.run(list(map(str,command)),cwd=r,env=env,capture_output=True,text=True)
 assert (p.returncode==0)==(d in (0,20));steps.append(dict(command=list(map(str,command)),returncode=p.returncode,expected_rejection=d not in (0,20),output=p.stdout+p.stderr))
for d in (0,40,-40,20):
 command=[gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-DBOARD_DQ_CURRENT_LOOP=1','-DBOARD_REF_CURRENT_LOOP=0','-DBOARD_DQ_REFERENCE_MA='+str(d),configuration]
 p=subprocess.run(list(map(str,command)),cwd=r,env=env,capture_output=True,text=True)
 assert (p.returncode==0)==(d!=20);steps.append(dict(command=list(map(str,command)),returncode=p.returncode,expected_rejection=d==20,output=p.stdout+p.stderr))
configuration.write_text('#include "board_config.h"\n_Static_assert(BOARD_DQ_REFERENCE_MA==20 && BOARD_DQ_PROFILE_ID==0x40009 && BOARD_REF_KP_MILLI==1000,"ARM default");\n',encoding='utf8')
run([gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-D__arm__',configuration])
configuration.write_text('#include "board_config.h"\n_Static_assert(!BOARD_REF_CURRENT_LOOP && BOARD_DQ_REFERENCE_MA==0,"DQ disabled");\n',encoding='utf8')
run([gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-D__arm__','-DBOARD_DQ_CURRENT_LOOP=0',configuration])
oracle=out/'bounded_oracle.exe'
run([gcc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-pedantic','-I',r/'control_core',r/'control_core/current_control.c',r/'control_core/foc_math.c',r/'tests/control_core/test_current_control_bounded.c','-lm','-o',oracle])
print(run([oracle]).strip())
assert parse_line(b"P1F1,FAILED_CONTROL_TIMING\r\n")["hint"]=="FAILED_CONTROL_TIMING"
assert parse_line(b"FW1,02-16-55,DQ_REF_ZERO_10NF_ADC250\r\n")
assert parse_line(b"FW1,02-16-41,DQ_REF_ZERO_10NF_HIGH250\r\n")
assert parse_line(b"FW1,02-19-33,DQ_REF_Q20_10NF_ADC250\r\n")
assert parse_line(b"FW1,30-20-04,DQ_REF_Q20_KP1_10NF_ADC250\r\n")
ref_oracle=out/'ref_kcl_oracle.exe'
run([gcc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-I',r/'control_core',r/'tests/control_core/test_ref_shadow.c','-lm','-o',ref_oracle])
print(run([ref_oracle]).strip())
for kp_test in (500,1000,1500):
 command=[gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-DBOARD_REF_KP_MILLI='+str(kp_test),configuration]
 p=subprocess.run(list(map(str,command)),cwd=r,env=env,capture_output=True,text=True)
 assert (p.returncode==0)==(kp_test in (500,1000))
comparisons=[]
for reference,kp in ((0,500),(20,500),(20,1000)):
 vector=0
 tag=f'{reference}_kp{kp}'
 define=['-DBOARD_REF_KP_MILLI='+str(kp),'-DBOARD_DQ_VECTOR_DIAGNOSTIC='+str(vector),'-DBOARD_DQ_REFERENCE_MA='+str(reference),'-DBOARD_REF_CURRENT_LOOP=1'];objects=[]
 for p in sources:
  obj=out/(tag+'_'+p.stem+'.o');run([gcc,'-std=c11',*flags,*define,'-c',p,'-o',obj]);objects.append(obj)
 board=out/(tag+'_board.o');cpp=[gcc.parent/'g++.exe','-std=c++11',*flags,*define]
 run([*cpp,'-include',model/'linkage.h','-x','c++','-c',fw/'board/board_pwm.c','-o',board])
 exe=out/(tag+'.exe');run([*cpp,r/'tests/m1/test_ref_current.cpp',board,*objects,'-Wl,--wrap=motor_runtime_poll_feedback','-Wl,--wrap=current_control_step_phase14','-lm','-o',exe])
 text=run([exe]);print(text)
 parsed=reports(text.encode());assert len(parsed)==1 and parsed[0]['configuration']['cfg']==((0x40009 if kp==1000 else 0x40008) if reference else 0x40007)
 points=parsed[0]['points'];assert len(points)>=245
 assert parsed[0]['accepted'] is False
 if reference==20:
  assert parse_line(("FW1,02-19-33,DQ_REF_Q20_10NF_ADC250\r\n").encode())['mode']=='DQ_REF_Q20_10NF_ADC250'
  assert max(p['reference'] for p in points)==20 and points[0]['reference']==0 and points[-1]['reference']<=1
  print('HOST LOCKED RL MODEL ONLY',json.dumps(parsed[0]['tracking']))
  metric=dict(kp=str(kp),end_iq=points[-1]['iq'],plateau_peak=max(p['iq'] for p in points[100:225]),fall_mae=sum(abs(p['iq']-p['reference']) for p in points[225:])/25,rise_first18=next((i for i,p in enumerate(points) if p['iq']>=18),None))
  metric.update(parsed[0]['tracking'])
  comparisons.append(metric)
  print('PI_METRICS',json.dumps(metric))
  assert parsed[0]['kp_V_per_A']==kp/1000
  assert 0<=metric['end_iq']<=20 and metric['plateau_peak']<=25
  assert parsed[0]['tracking']['platform_mean_abs_q_error_mA']<3
  assert 17<=parsed[0]['tracking']['platform_mean_iq_mA']<=23
  assert any(p['ccr_u']!=p['ccr_v'] or p['ccr_v']!=p['ccr_w'] for p in points)
  assert max(abs(p['id']) for p in points)<3
 else:
  device_frames=[f.rstrip(b'\r\n')+b'\r\n' for f in re.findall(rb'P1K1,[0-9A-F,]+\r?\n',text.encode())]
  assert [parse_device(f)['reason'] for f in device_frames]==[8,11]

  # 首失败帧先于对应动作头；两个Reset串联不能把旧原因带入成功动作。
  nominal=text.encode().split(b'P1K1,',1)[0]
  assert reports(device_frames[0]+nominal)[0]['device_failure']['reason']==8
  joined=reports(device_frames[0]+nominal+nominal)
  assert 'device_failure' in joined[0] and 'device_failure' not in joined[1]
  for f in device_frames:assert parse_line(f)['format']=='P1K1'

  # 新cfg捕获201us仅报告；旧normal/diag预算不得跟着改。
  changed=[]
  for raw in text.encode().splitlines():
   if raw.startswith((b'P1D0,',b'P1D1,')):
    fields=raw.split(b',');fields[4 if fields[0]==b'P1D0' else 9]=b'000000C9'
    body=b','.join(fields[:-1])+b',';changed.append(body+f'{binascii.crc_hqx(body,0xffff):04X}'.encode()+b'\r\n')
  assert reports(b''.join(changed))[0]['accepted'] is False




  assert max(abs(p['candidate_u_0p1mA']) for p in points)<10
  assert max(abs(p['candidate_v_0p1mA']) for p in points)<10
  assert all(p['ref_u_0p1mA']>500 and abs(p['id'])<2 and abs(p['iq'])<2 for p in points)
 evidence['result']='PASS';previous.write_text(json.dumps(evidence,indent=2)+'\n')
 (out/f'trace_{tag}.txt').write_text(text)
(out/'kp_comparison.json').write_text(json.dumps(comparisons,indent=2))
