"""真实前台电流环/寄存器/生命周期集成；只运行主机，不访问串口或硬件。"""
from pathlib import Path
from dq_report import reports,parse,parse_trace,trace_reports,parse_device,REF_SPEED_CFG,REF_KI300_CFG,REF_KI250_CFG,REF_POSITION_CFG,REF_REVERSAL_CFG,REF_REVERSAL_KI500_CFG
from sensor_capture import parse_line
from joint_report import COUNT_RAD, MODES, PI_CURRENT_CONFIG, PI_LOAD_CONFIG, PI_FULL_CURRENT_CONFIG, compare_disturbances, read_log
from motor_experiments import record_frf
import subprocess,os,json,hashlib,re,sys,binascii
r=Path(__file__).resolve().parents[1];fw=r/'firmware/stm32f103';out=r/'build/ref_current_host';out.mkdir(parents=True,exist_ok=True)
gcc=Path('D:/mingw64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(gcc.parent)+os.pathsep+env.get('PATH','')
model=r/'tests/m1/pwm_model';inc=[flag for p in (out,model,fw/'board',fw/'app',r/'control_core') for flag in ('-I',str(p))]
flags=['-O2','-g','-Wall','-Wextra','-Werror','-pedantic',*inc,'-DBOARD_DQ_CURRENT_LOOP=1','-DBOARD_ALIGNMENT_MODE=2']
sources=[fw/p for p in ('app/motor_runtime.c','app/command.c','app/current_loop.c','app/diag_trace.c','board/sample_frame.c')]+[r/'control_core'/p for p in ('feedback.c','sensor_input.c','current_control.c','foc_math.c','joint_control.c')]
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
assert production.index('if (trip_reason)') < production.index('uint32_t computed=')
assert production.index('bool still_current=') < production.index('uint32_t computed=')
assert production.index('loop_point_t prepared=') < production.index('mask=board_enter_critical();',production.index('loop_point_t prepared='))
steps=[]
inputs=[r/'tests/m1/test_ref_current.cpp',*sources,fw/'board/board_pwm.c',fw/'Core/Src/main.c',fw/'Core/Src/tim.c',fw/'m1_sampling.ioc',fw/'project_sources.json',r/'docs/dq_current_loop.md',r/'docs/pi_kp_comparison.md',r/'tests/m1/test_pwm_gate.cpp',r/'tests/m1/test_dq_current.cpp',r/'tests/control_core/test_current_control_bounded.c',Path(__file__),r/'tools/dq_report.py',r/'tools/sensor_capture.py']
inputs+=list((fw/'app').glob('*.h'))+list((fw/'board').glob('*.h'))+list((r/'control_core').glob('*.h'))+list(model.glob('*.h'))
inputs.append(r/"tests/control_core/test_ref_shadow.c")
inputs.append(fw/'board/board_io.c')
inputs.extend((r/'tools/joint_report.py',r/'tools/motor_experiments.py'))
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
# 编译期 scope：REF 静态指令与换向工况，legacy 仍只使用 0/±40 mA。
configuration=out/'ref_config.c';configuration.write_text('#include "board_config.h"\n',encoding='utf8')
for d in (0,20,40,-20):
 command=[gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-DBOARD_DQ_CURRENT_LOOP=1','-DBOARD_REF_CURRENT_LOOP=1','-DBOARD_DQ_REFERENCE_MA='+str(d),configuration]
 p=subprocess.run(list(map(str,command)),cwd=r,env=env,capture_output=True,text=True)
 assert (p.returncode==0)==(d in (0,20));steps.append(dict(command=list(map(str,command)),returncode=p.returncode,expected_rejection=d not in (0,20),output=p.stdout+p.stderr))
for d in (0,40,-40,20):
 command=[gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-DBOARD_DQ_CURRENT_LOOP=1','-DBOARD_REF_CURRENT_LOOP=0','-DBOARD_DQ_REFERENCE_MA='+str(d),configuration]
 p=subprocess.run(list(map(str,command)),cwd=r,env=env,capture_output=True,text=True)
 assert (p.returncode==0)==(d!=20);steps.append(dict(command=list(map(str,command)),returncode=p.returncode,expected_rejection=d==20,output=p.stdout+p.stderr))
arm_configurations = (
    ((), '!BOARD_SPEED_LOOP && BOARD_DQ_REFERENCE_MA==20 && BOARD_DQ_PROFILE_ID==0x4000B && BOARD_REF_KP_MILLI==500 && BOARD_REF_KI==300'),
    (('-DBOARD_REF_KI=150', '-DBOARD_DQ_REFERENCE_MA=20'),
     '!BOARD_JOINT_MODE && !BOARD_SPEED_LOOP && !BOARD_POSITION_LOOP && BOARD_DQ_PROFILE_ID==0x40008 && BOARD_REF_KP_MILLI==500 && BOARD_REF_KI==150'),
    (('-DBOARD_REF_KI=250', '-DBOARD_DQ_REFERENCE_MA=20'),
     '!BOARD_JOINT_MODE && !BOARD_SPEED_LOOP && !BOARD_POSITION_LOOP && BOARD_DQ_PROFILE_ID==0x4000D && BOARD_REF_KP_MILLI==500 && BOARD_REF_KI==250'),
    (('-DBOARD_REF_KI=250', '-DBOARD_DQ_REFERENCE_MA=60'),
     '!BOARD_JOINT_MODE && !BOARD_SPEED_LOOP && !BOARD_POSITION_LOOP && BOARD_DQ_PROFILE_ID==0x4000E && BOARD_REF_KI==250'),
    (('-DBOARD_REF_KI=500', '-DBOARD_DQ_REFERENCE_MA=60'),
     '!BOARD_JOINT_MODE && !BOARD_SPEED_LOOP && !BOARD_POSITION_LOOP && BOARD_DQ_PROFILE_ID==0x4000F && BOARD_REF_KP_MILLI==500 && BOARD_REF_KI==500'),
    (('-DBOARD_REF_KP_MILLI=500',), 'BOARD_DQ_PROFILE_ID==0x40008 && BOARD_REF_KI==150'),
    (('-DBOARD_REF_KP_MILLI=1000',), 'BOARD_DQ_PROFILE_ID==0x40009 && BOARD_REF_KI==150'),
    (('-DBOARD_SPEED_LOOP=1',), 'BOARD_SPEED_LOOP && !BOARD_POSITION_LOOP && BOARD_DQ_REFERENCE_MA==0 && BOARD_DQ_PROFILE_ID==0x4000A && BOARD_REF_KI==150'),
    (('-DBOARD_POSITION_LOOP=1', '-DBOARD_REF_KI=150'), 'BOARD_POSITION_LOOP && BOARD_SPEED_LOOP && BOARD_DQ_REFERENCE_MA==0 && BOARD_DQ_PROFILE_ID==0x4000C'),
)
for defines, contract in arm_configurations:
 configuration.write_text(f'#include "board_config.h"\n_Static_assert({contract},"ARM profile");\n',encoding='utf8')
 run([gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-D__arm__',*defines,configuration])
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
assert parse_line(b"FW1,30-00-00,DQ_REF_Q20_KI300_10NF_ADC250\r\n")
assert parse_line(b"FW1,07-00-00,DQ_REF_Q20_KI250_10NF_ADC250\r\n")
ref_oracle=out/'ref_kcl_oracle.exe'
run([gcc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-I',r/'control_core',r/'tests/control_core/test_ref_shadow.c','-lm','-o',ref_oracle])
print(run([ref_oracle]).strip())
for kp_test in (500,1000,1500):
 command=[gcc,'-std=c11','-fsyntax-only','-I',fw/'board','-DBOARD_REF_KP_MILLI='+str(kp_test),configuration]
 p=subprocess.run(list(map(str,command)),cwd=r,env=env,capture_output=True,text=True)
 assert (p.returncode==0)==(kp_test in (500,1000))
def run_ref_profile(tag, define):
 objects=[]
 for p in sources:
  obj=out/(tag+'_'+p.stem+'.o');run([gcc,'-std=c11',*flags,*define,'-c',p,'-o',obj]);objects.append(obj)
 board=out/(tag+'_board.o');cpp=[gcc.parent/'g++.exe','-std=c++11',*flags,*define]
 run([*cpp,'-include',model/'linkage.h','-x','c++','-c',fw/'board/board_pwm.c','-o',board])
 exe=out/(tag+'.exe');run([*cpp,r/'tests/m1/test_ref_current.cpp',board,*objects,'-Wl,--wrap=motor_runtime_poll_feedback','-Wl,--wrap=current_control_step_phase14','-lm','-o',exe])
 return run([exe])

comparisons=[]
for reference,kp,ki,motion in ((0,500,150,''),(20,500,150,''),(20,1000,150,''),(20,500,300,''),(20,500,250,''),(0,500,150,'speed'),(0,500,150,'position')):
 tag = motion or f'{reference}_kp{kp}' + (f'_ki{ki}' if ki != 150 else '')
 define = [f'-DBOARD_REF_KP_MILLI={kp}', f'-DBOARD_REF_KI={ki}',
           '-DBOARD_DQ_VECTOR_DIAGNOSTIC=0', f'-DBOARD_DQ_REFERENCE_MA={reference}', '-DBOARD_REF_CURRENT_LOOP=1']
 if motion:
  define.append(f'-DBOARD_{motion.upper()}_LOOP=1')
 text=run_ref_profile(tag, define);print(text)
 parsed = reports(text.encode())
 cfg = {'speed': REF_SPEED_CFG, 'position': REF_POSITION_CFG}.get(motion)
 if cfg is None:
  cfg = 0x40007 if not reference else {250: REF_KI250_CFG, 300: REF_KI300_CFG}.get(ki, 0x40009 if kp == 1000 else 0x40008)
 assert len(parsed) == 1 and parsed[0]['configuration']['cfg'] == cfg
 assert parsed[0]['ki_V_per_A_s'] == ki
 points=parsed[0]['points'];assert len(points)>=245
 assert parsed[0]['accepted'] is False
 if motion == 'position':
  assert parsed[0]['status'] == 'POSITION_CAPTURE' and parsed[0]['configuration']['reason'] == 4
  assert parse_line(b'FW1,30-00-00,DQ_REF_POSITION_10NF_ADC250\r\n')['mode'] == 'DQ_REF_POSITION_10NF_ADC250'
  assert all(p['speed_measured_rad_s'] is None and p['speed_ref_mrad_s'] == p['reference'] == 0 for p in points[:10])
  assert all(p['position_count'] == 0 and p['speed_ref_mrad_s'] == 300 and p['reference'] == 15 for p in points[45:70])
  assert points[86]['angle'] == 0 and points[86]['position_count'] == 24
  assert all(p['position_count'] == 120 and p['speed_ref_mrad_s'] == -92 and p['reference'] == -5 for p in points[155:165])
  assert all(p['position_count'] == 96 and p['speed_ref_mrad_s'] == p['reference'] == 0 for p in points[215:225])
 elif motion == 'speed':
  assert parsed[0]['status'] == 'SPEED_CAPTURE' and parsed[0]['configuration']['reason'] == 4
  assert parse_line(b'FW1,30-00-00,DQ_REF_SPEED_10NF_ADC250\r\n')['mode'] == 'DQ_REF_SPEED_10NF_ADC250'
  assert all(p['speed_measured_rad_s'] is None and p['reference'] == 0 for p in points[:10])
  assert all(p['speed_target_rad_s'] == .3 and p['reference'] == 15 for p in points[45:70])
  assert all(.75 <= p['speed_measured_rad_s'] <= .78 and p['reference'] == -20 for p in points[100:115])
  assert all(-.78 <= p['speed_measured_rad_s'] <= -.75 and p['reference'] == 20 for p in points[145:160])
  assert any(0 < p['reference'] < 15 for p in points[235:])
 elif reference==20:
  assert parse_line(("FW1,02-19-33,DQ_REF_Q20_10NF_ADC250\r\n").encode())['mode']=='DQ_REF_Q20_10NF_ADC250'
  assert max(p['reference'] for p in points)==20 and points[0]['reference']==0 and points[-1]['reference']<=1
  print('HOST LOCKED RL MODEL ONLY',json.dumps(parsed[0]['tracking']))
  metric=dict(kp=str(kp),ki=ki,end_iq=points[-1]['iq'],plateau_peak=max(p['iq'] for p in points[100:225]),fall_mae=sum(abs(p['iq']-p['reference']) for p in points[225:])/25,rise_first18=next((i for i,p in enumerate(points) if p['iq']>=18),None))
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
baseline, _, ki300, ki250 = comparisons
for candidate in (ki250, ki300):
 assert candidate['rise_first18'] < baseline['rise_first18']
 assert candidate['fall_mae'] < baseline['fall_mae']
 assert candidate['platform_mean_abs_q_error_mA'] <= baseline['platform_mean_abs_q_error_mA']
 assert candidate['plateau_peak'] <= baseline['plateau_peak']
(out/'kp_comparison.json').write_text(json.dumps(comparisons,indent=2))

reversals = []
for gain, config, tag, mode in (
    (250, REF_REVERSAL_CFG, 'current_q60_reversal', 'DQ_REF_Q60_REV_ADC250'),
    (500, REF_REVERSAL_KI500_CFG, 'current_q60_reversal_ki500', 'DQ_REF_Q60_REV_KI500_ADC250'),
):
    reversal_text = run_ref_profile(tag, ['-DBOARD_REF_CURRENT_LOOP=1',
        '-DBOARD_DQ_REFERENCE_MA=60', f'-DBOARD_REF_KI={gain}'])
    reversal_raw = b''.join(line.encode()+b'\r\n' for line in reversal_text.splitlines() if line)
    (out/f'{tag}.log').write_bytes(reversal_raw)
    assert parse_line(reversal_raw.splitlines(keepends=True)[0])['mode'] == mode
    complete = next(r for r in reports(reversal_raw) if r['configuration']['reason']==4)
    assert complete['configuration']['cfg']==config and complete['status']=='CURRENT_REVERSAL_CAPTURE'
    assert complete['kp_V_per_A']==.5 and complete['ki_V_per_A_s']==gain
    samples = complete['points']
    assert len(samples)==250 and all(p['reference']==0 for p in samples[195:])
    assert samples[50]['reference']==60 and samples[147]['reference']==-60
    tracking = complete['tracking']
    assert tracking['feedback_crossing_lag_ms'] is not None and tracking['return_to_5mA_ms'] is not None
    reversals.append(tracking)
    print(f"PASS Q60 Ki={gain}: 250 CRC samples, crossing and zero hold, both 90-degree stop limits")
for metric in ('feedback_crossing_lag_ms', 'return_to_5mA_ms'):
    assert reversals[1][metric] < reversals[0][metric]

captures=[]
for mode, pulse, boundary in [(m, p, 0) for m in (1, 2, 3) for p in (0, 1, 2)] + [(3, 0, 1)]:
 tag=f'joint_{mode}_{pulse}_{boundary}'
 text=run_ref_profile(tag, ['-DBOARD_REF_CURRENT_LOOP=1', f'-DBOARD_JOINT_MODE={mode}',
                            f'-DBOARD_JOINT_PULSE={pulse}', f'-DBOARD_JOINT_BOUNDARY={boundary}'])
 trace=out/f'trace_{tag}.log'
 # Windows C 运行库可能在已有 CRLF 外再写 CR，保留协议端实际生成的 CRLF。
 trace.write_bytes(b''.join(line.encode()+b'\r\n' for line in text.splitlines() if line))
 report, points=read_log(trace)
 cfg=0x40200+mode+0x10*boundary
 assert report['status']=='PASS' and report['mode']==MODES[cfg], report
 assert report['header']['cfg']==cfg and report['header']['pulse']==pulse
 assert trace.read_bytes().count(b"P1J0,")==2
 assert len(points)==200 and any(point['iq_ref_uA'] for point in points)
 assert points[60]['pulse_uA']==(6000 if pulse==1 else -6000 if pulse==2 else 0)
 # 集成模型保持编码器不动，PI 反馈速度必须为零，MPC 仍记录 ESO 的内部速度。
 assert (any(point['speed_mrad_s'] for point in points))==(mode==3)
 captures.append((report, points))
 if mode==3 and pulse==2:
  damaged=out/'trace_joint_crc_error.log'
  damaged.write_bytes(trace.read_bytes().replace(b'P1J1,00000001', b'P1J1,00000000', 1))
  failed,_=read_log(damaged)
  assert failed['status']=='FAIL' and 'CRC' in failed['error']
 print(f"PASS {tag}: production ADC/PendSV/UEV, stop, 200 CRC frames and report")
compare_disturbances(captures)
assert all(run.get('disturbance_comparison',{}).get('baseline_runs')==1
           for run,_ in captures if run['header']['pulse'])
assert all('disturbance_comparison' not in run for run,_ in captures if not run['header']['pulse'])
# 两次静止角输入的合成已验帧，叠加可手算的 20 count 时间段核对指标。
base_run,base_points=captures[0]
pulse_run,_=captures[1]
shifted=[dict(point, position_count=point['position_count'] + (20 if 56 <= index < 72 else 0))
         for index,point in enumerate(base_points)]
compare_disturbances([(base_run, base_points), (pulse_run, shifted)])
relative=pulse_run['disturbance_comparison']
assert abs(relative['peak_deviation_mrad'] - 20000*COUNT_RAD)<1e-8
assert abs(relative['rms_deviation_mrad'] - 20000*COUNT_RAD*(16/34)**0.5)<1e-8
assert relative['recovery_to_baseline_ms']==20
current_check = out/'joint_pi_current_check.log'
text = run_ref_profile('joint_pi_current_check', ['-DBOARD_REF_CURRENT_LOOP=1', '-DBOARD_JOINT_MODE=1',
                                                   '-DJOINT_PI_CURRENT_TEST=1'])
current_check.write_bytes(b''.join(line.encode()+b'\r\n' for line in text.splitlines() if line))
report, points = read_log(current_check)
assert report['status']=='PASS' and report['header']['cfg']==PI_CURRENT_CONFIG, report
# 条件积分在下一次积分增量可能越界时会冻结，稳态可比限值低不足一拍（0.3 mA）。
assert 39700 <= max(abs(point['iq_ref_uA']) for point in points) <= 40000
assert all(point['iq_ref_uA'] % 2 == 0 for point in points)
print("PASS joint_pi_current_check: production ADC/PendSV/UEV, 40 mA limit and 2 mA/step")
load_check = out/'joint_pi_load_check.log'
text = run_ref_profile('joint_pi_load_check', ['-DBOARD_REF_CURRENT_LOOP=1', '-DBOARD_JOINT_MODE=1',
                                               '-DJOINT_PI_CURRENT_TEST=2'])
load_check.write_bytes(b''.join(line.encode()+b'\r\n' for line in text.splitlines() if line))
report, points = read_log(load_check)
assert report['status']=='PASS' and report['header']['cfg']==PI_LOAD_CONFIG, report
assert 249350 <= max(abs(p['iq_ref_uA']) for p in points) <= 250000
assert max(abs(p['iq_mA']) for p in points) >= 240
assert all(p['iq_ref_uA'] % 8 == 0 for p in points)
print("PASS joint_pi_load_check: production 250 mA, independent ADC and dq trip tests")
full_check = out/'joint_pi_full_check.log'
text = run_ref_profile('joint_pi_full_check', ['-DBOARD_REF_CURRENT_LOOP=1', '-DBOARD_JOINT_MODE=1',
                                               '-DJOINT_PI_CURRENT_TEST=3'])
full_check.write_bytes(b''.join(line.encode()+b'\r\n' for line in text.splitlines() if line))
report, points = read_log(full_check)
assert report['status']=='PASS' and report['header']['cfg']==PI_FULL_CURRENT_CONFIG, report
assert max(abs(p['iq_ref_uA']) for p in points) > 250000
assert all(p['iq_ref_uA'] % 25 == 0 for p in points)
print("PASS joint_pi_full_check: production trajectory, extended range, ADC/dq/STOP/BKIN tests")
wide_oracle = out/'bounded_wide_oracle.exe'
run([gcc, '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-pedantic', '-DJOINT_PI_CURRENT_TEST=3',
     '-I', r/'control_core', r/'control_core/current_control.c', r/'control_core/foc_math.c',
     r/'tests/control_core/test_current_control_bounded.c', '-lm', '-o', wide_oracle])
print(run([wide_oracle]).strip())
for hz in (20, 40, 100):
 tag=f'current_frf_{hz}'
 trace=out/f'{tag}.log'
 text=run_ref_profile(tag, ['-DBOARD_REF_CURRENT_LOOP=1', f'-DBOARD_CURRENT_FRF_HZ={hz}'])
 trace.write_bytes(b''.join(line.encode()+b'\r\n' for line in text.splitlines() if line))
 frequency, _, points, _=record_frf(trace)
 assert trace.read_bytes().count(b"P1D0,")==2
 assert hz==frequency and len(points)==250
 assert min(p['reference'] for p in points)<=-7 and max(p['reference'] for p in points)>=7
 assert any(p['iq'] for p in points)
 if hz==20:
  # 错序横幅及只含历史 12 字段的合法 CRC 记录均不能证明本次 REF 频响。
  lines=trace.read_bytes().splitlines(keepends=True)
  first=next(i for i,line in enumerate(lines) if line.startswith(b'P1D1,'))
  legacy=b','.join(lines[first].split(b',')[:13])+b','
  old_point=legacy+f'{binascii.crc_hqx(legacy,0xffff):04X}\r\n'.encode()
  from unittest import TestCase
  for malformed, reason in ((lines[1:]+lines[:1], 'header'),
                            (lines[:first]+[old_point]+lines[first+1:], 'layout')):
   damaged=out/'invalid_frf.log'
   damaged.write_bytes(b''.join(malformed))
   with TestCase().assertRaisesRegex(ValueError, reason):
    record_frf(damaged)
 print(f"PASS {tag}: frequency input, production current loop and CRC trace")

# This table is only used by the host fixture and never by a normal Keil target.
(out/'joint_cogging_table.h').write_text(
 "#define JOINT_COGGING_START 7437u\n#define JOINT_COGGING_STEP 16u\n"
 "#define JOINT_COGGING_POINTS 5u\n#define JOINT_COGGING_TABLE_UA {-3000,-1000,1000,2000,3000}\n",
 encoding='ascii')
for mode in (1, 2):
 tag=f'cogging_{mode}'
 trace=out/f'{tag}.log'
 text=run_ref_profile(tag, ['-DBOARD_REF_CURRENT_LOOP=1','-DBOARD_JOINT_MODE=1',
                            f'-DBOARD_JOINT_COGGING={mode}'])
 trace.write_bytes(b''.join(line.encode()+b'\r\n' for line in text.splitlines() if line))
 report, points=read_log(trace)
 assert report['status']=='PASS' and report['header']['cfg']==0x40300+mode,report
 assert all(point['raw_angle']==7453 for point in points)
 assert all(point['cogging_uA']==(-1000 if mode==2 else 0) for point in points)
 print(f"PASS {tag}: sweep, absolute angle and production compensation telemetry")
evidence['result']='PASS';previous.write_text(json.dumps(evidence,indent=2)+'\n')
