"""解析P1D0/P1D1停机后RAM块与P1T*原始诊断记录；不打开串口，不应用电零位或控制参数。"""
import binascii,json,re,sys
from pathlib import Path

HEADER='cfg ref count compute latency bench failed start sum_u sum_v zero pole_pairs fault reason'.split()
TRIP='reason sequence t u v angle detail'.split()
POINT='index sequence t reference id iq vd vq compute latency limited angle duty raw_u raw_v'.split()
TRACE_HEADER='version pre body total complete overflow frozen trip first freeze_reason freeze_sequence configs generation'.split()
TRACE_TIMER='stage generation read cr1 cr2 ccmr1 ccmr2 ccer bdtr'.split()
TRACE_TIMING='stage read psc arr rcr ccr1 ccr2 ccr3'.split()
TRACE_GPIO='stage read crh mapr idr moe preload'.split()
TRACE_SAMPLE='index sequence completed before after raw_u raw_v angle tim1 tim2 pins flags dir stage'.split()
TRACE_TAIL='actual total pre body complete overflow'.split()
TRACE_LAYOUT={'P1T0':TRACE_HEADER,'P1T1':TRACE_SAMPLE,'P1T2':TRACE_TIMER,
              'P1T3':TRACE_TIMING,'P1T4':TRACE_GPIO,'P1T5':TRACE_TAIL}
FLAG_VALID,FLAG_EDGE,FLAG_PRE,FLAG_POST=1,2,4,8
# 四点标定的固定序列与P1D0零偏分母；来自固件BOARD_DQ_CAL_*常量，工具端只做交叉核对。
CAL_DUTIES=(0,540,900,1260)
CAL_POINT_US=20000   # 每点窗口
CAL_SETTLE_US=10000  # 每点前10ms丢弃，只平均后10ms
NOMINAL_A_PER_COUNT=3.3/(4096*0.02*50) # 名义增益，不是绝对电流校准
def signed(x):return x-0x100000000 if x&0x80000000 else x

DEVICE_REASONS={1:'submit_pending',2:'submit_generation',3:'submit_output_config',4:'submit_moe',5:'submit_sample',6:'submit_update_snapshot',7:'submit_before225',8:'submit_after500',9:'submit_sample_age450',10:'submit_ccr',11:'write_cross_uev',12:'write_over20',13:'write_output_config',14:'write_moe',21:'apply_update_snapshot',22:'apply_output_config',23:'apply_moe',24:'apply_generation',25:'apply_before740',26:'apply_after810',27:'apply_control_state',31:'bkin',32:'ssi_busy',33:'dma_frame',34:'adc_dual_jeoc',35:'nfault',36:'adc_phase',40:'diagnostic_switch',41:'start_uev_qualification',42:'start_moe_recheck',43:'start_preload_recheck',44:'start_commit',45:'stale_cc4',46:'cc4_driver_window',63:'runtime_device_fallback'}
def parse_device(raw):
    if not re.fullmatch(rb'P1K1,(?:[0-9A-F]{8},){5}[0-9A-F]{4}\r\n',raw):raise ValueError('device frame format')
    parts=raw[:-2].split(b',')
    if binascii.crc_hqx(raw[:-6],0xffff)!=int(parts[-1],16):raise ValueError('device frame CRC')
    r=dict(zip(('cfg','reason','sequence','device_us','detail'),(int(p,16) for p in parts[1:-1])))
    name=DEVICE_REASONS.get(r['reason'],'startup_gate_'+str(r['reason']))
    # 40007旧版本也用8/26表示固定时间窗；CRC本身不含FW1，不能臆猜历史版本。
    if r['cfg']==0x40007:name={8:'submit_cycle_or_legacy_window',26:'apply_cycle_or_legacy_window'}.get(r['reason'],name)
    if r['cfg'] in (0x40008,0x40009):name={8:'submit_sample_cycle',26:'apply_wrong_uev'}.get(r['reason'],name)
    r.update(format='P1K1',reason_name=name,accepted=False)
    return r

def parse(raw):
    if not raw.endswith(b'\r\n') or not re.fullmatch(rb'P1(?:D[01]|E1),(?:[0-9A-F]{8},)+[0-9A-F]{4}\r\n',raw):
        raise ValueError('DQ frame format')
    parts=raw[:-2].split(b',');keys=HEADER if parts[0]==b'P1D0' else (TRIP if parts[0]==b'P1E1' else POINT)
    if parts[0]==b'P1D1' and len(parts)==14:keys=POINT[:12]
    live=parts[0]==b'P1D1' and len(parts)==len(POINT)+9
    if live:keys=POINT+'ccr_u ccr_v ccr_w ref_u_0p1mA ref_v_0p1mA candidate_u_0p1mA candidate_v_0p1mA'.split()
    shadow=parts[0]==b'P1D1' and len(parts)==len(POINT)+7
    if shadow:keys=POINT+'applied_ccr ref_u_0p1mA ref_v_0p1mA candidate_u_0p1mA candidate_v_0p1mA'.split()
    if len(parts)!=len(keys)+2 or binascii.crc_hqx(raw[:-6],0xffff)!=int(parts[-1],16):raise ValueError('DQ width/CRC')
    result=dict(zip(keys,[int(p,16) for p in parts[1:-1]]));result['format']=parts[0].decode()
    for key in (('ref',) if result['format']=='P1D0' else (('detail',) if result['format']=='P1E1' else ('reference','id','iq','vd','vq'))):
        result[key]=signed(result[key])
    if live:
        for key in keys[-4:]:result[key]=signed(result[key])
        result['refmode']='feedback_assumed_10nF'
    if shadow:
        for key in keys[-4:]:result[key]=signed(result[key])
        result['refmode']='shadow'
        if result['applied_ccr'] not in (*CAL_DUTIES,65535):raise ValueError('invalid REF duty')
        result['ref_valid']=result['applied_ccr'] in CAL_DUTIES
    if result['format']=='P1E1' and not (1<=result['reason']<=9 and result['u']<=4095 and result['v']<=4095 and result['angle']<=16383):raise ValueError('DQ trip fields')
    return result

def analyze(header,points):
    if header['cfg']!=0x40001 or header['ref'] not in (0,40,-40) or header['zero']!=7453 or header['pole_pairs']!=7:
        raise ValueError('DQ configuration identity')
    if header['fault'] or header['reason']!=4 or header['failed'] or header['bench']!=32 or header['compute']>200:
        raise ValueError('DQ fault/incomplete timing qualification')
    if not 245<=header['count']<=256 or len(points)!=header['count']:raise ValueError('DQ incomplete transient')
    plateau=[]
    for i,p in enumerate(points):
        if p['index']!=i or p['compute']>200 or not 740<=p['latency']<=810 or p['limited'] not in (0,1) or p['angle']>16383:
            raise ValueError('DQ record ordering/timing/range')
        if i and ((p['sequence']-points[i-1]['sequence'])&0xffffffff!=1 or not 990<=(p['t']-points[i-1]['t'])&0xffffffff<=1010):
            raise ValueError('DQ dropped sample')
        elapsed=(p['t']-header['start'])&0xffffffff
        if not 0<elapsed<250000 or (i==0 and elapsed>500) or abs(p['reference'])>40 or abs(p['id'])>80 or abs(p['iq'])>80 or p['vd']**2+p['vq']**2>401**2:
            raise ValueError('DQ stimulus/time envelope')
        if 180000<=elapsed<225000:plateau.append(abs(p['reference']-p['iq']))
    if not plateau:raise ValueError('DQ missing plateau')
    return dict(configuration=header,points=len(points),plateau_max_q_error_mA=max(plateau),
        maximum_abs_id_mA=max(abs(p['id']) for p in points),peak_measured_iq_mA=max(abs(p['iq']) for p in points),
        maximum_observed_compute_us=max(p['compute'] for p in points),maximum_sample_to_apply_us=max(p['latency'] for p in points),
        voltage_limited_samples=sum(p['limited'] for p in points),last_reference_mA=points[-1]['reference'],last_measured_iq_mA=points[-1]['iq'],
        calibration_verified=False,absolute_current_verified=False,electrical_zero_candidate_used_in_RAM=True,parameters_persisted=False,
        limits='1kHz nominal currents, p7/d+1/candidate zero; tracking does not prove zero or phase order; PWM is stopped before exporting')

def finish_block(header,points,trip):
    refmode={0x40004:'shadow_assumed_1nF',0x40005:'shadow_assumed_10nF',0x40006:'shadow_assumed_10nF'}.get(header['cfg'])
    if refmode and any(p.get('refmode')!='shadow' for p in points):raise ValueError('missing REF shadow fields')
    if not refmode and header['cfg'] not in (0x40007,0x40008,0x40009) and any('refmode' in p for p in points):raise ValueError('unexpected REF shadow fields')
    if header['cfg'] in (0x40007,0x40008,0x40009):
        if any(p.get('refmode')!='feedback_assumed_10nF' for p in points):raise ValueError('missing REF feedback fields')
        if len(points)!=header['count']:raise ValueError('REF feedback count')
        for i,p in enumerate(points):
            if p['index']!=i or any(not 848<=p[k]<=952 for k in ('ccr_u','ccr_v','ccr_w')):raise ValueError('REF feedback ordering/CCR')
            if not 0<p['latency']<=1004:raise ValueError('REF feedback next-UEV timing')
            elapsed=(p['t']-header['start'])&0xffffffff
            requested=20 if header['cfg'] in (0x40008,0x40009) else 0
            ramp=min(elapsed/25000,1,(250000-elapsed)/25000)
            if not 0<elapsed<250000 or abs(p['reference']-requested*max(0,ramp))>.501:raise ValueError('REF reference ramp')
            target=(elapsed//1000+1)*1000
            if abs(elapsed+p['latency']-target)>4:raise ValueError('REF feedback wrong UEV cycle')
            if i and ((p['sequence']-points[i-1]['sequence'])&0xffffffff!=1 or not 990<=((p['t']-points[i-1]['t'])&0xffffffff)<=1010):raise ValueError('REF feedback sample continuity')
        expected=20 if header['cfg'] in (0x40008,0x40009) else 0
        if header['ref']!=expected:raise ValueError('REF requested current identity')
        plateau=[p for p in points if 100000<=((p['t']-header['start'])&0xffffffff)<225000]
        metrics=dict(platform_samples=len(plateau),platform_mean_iq_mA=sum(p['iq'] for p in plateau)/len(plateau) if plateau else None,
            platform_mean_reference_mA=sum(p['reference'] for p in plateau)/len(plateau) if plateau else None,
            platform_mean_abs_q_error_mA=sum(abs(p['iq']-p['reference']) for p in plateau)/len(plateau) if plateau else None)
        return dict(status='FAULT' if header['fault'] else 'REF_FEEDBACK_CAPTURE',accepted=False,tracking=metrics,
                    configuration=header,points=points,first_trip=trip,refmode='feedback_assumed_10nF',kp_V_per_A=1.0 if header['cfg']==0x40009 else 0.5,
                    absolute_current_verified=False,startup_benchmark='not_run_by_design')
    if header['fault'] or header['reason'] in (5,6):
        names={1:'raw_u',2:'raw_v',3:'inferred_w',4:'adc_endpoint',5:'sequence',6:'movement',7:'id',8:'iq',9:'q_tracking'}
        return dict(status='FAULT' if header['fault'] else 'STOPPED',accepted=False,configuration=header,refmode=refmode,
            first_trip=trip,first_trip_name=names.get(trip['reason']) if trip else 'unavailable',
            trace_records=len(points),trace_index_complete=len(points)==header['count'] and [p['index'] for p in points]==list(range(len(points))),
            calibration_verified=False,limits='Diagnostic fault block; does not pass250ms tracking acceptance')
    if header['cfg']==0x40002:
        if header['ref'] or header['zero']!=7453 or header['pole_pairs']!=7 or header['reason']!=4 or header['bench']!=32 or header['failed'] or header['compute']>200 or header['latency']:
            raise ValueError('Zero-vector diagnostic qualification')
        if not 15<=header['count']<=20 or len(points)!=header['count']:
            raise ValueError('Zero-vector observation count')
        for i,p in enumerate(points):
            if p['index']!=i or p['reference'] or p['vd'] or p['vq'] or p['latency'] or p['limited'] or p['compute']>200 or abs(p['id'])>80 or abs(p['iq'])>80 or p['angle']>16383:
                raise ValueError('Diagnostic is not a fixed zero-vector record')
            if i and ((p['sequence']-points[i-1]['sequence'])&0xffffffff!=1 or not 990<=(p['t']-points[i-1]['t'])&0xffffffff<=1010):
                raise ValueError('Diagnostic raw sequence gap')
        return dict(status='DIAGNOSTIC_COMPLETE',accepted=False,diagnostic_only=True,configuration=header,
            points=len(points),maximum_abs_id_mA=max(abs(p['id']) for p in points),maximum_abs_iq_mA=max(abs(p['iq']) for p in points),
            calibration_verified=False,limits='Fixed equal PWM, PI never applied; this is not closed-loop acceptance')
    if header['cfg']==0x40003 or refmode:
        if header['ref'] or header['zero']!=7453 or header['pole_pairs']!=7 or header['reason']!=4 or header['bench'] not in ((0,32) if header['cfg'] in (0x40005,0x40006) else (32,)) or header['failed'] or header['compute']>200 or header['latency']:
            raise ValueError('Four-point calibration qualification')
        if not 76<=header['count']<=86 or len(points)!=header['count']:
            raise ValueError('Four-point observation count')
        groups={d:[] for d in CAL_DUTIES}
        for i,p in enumerate(points):
            if (p['index']!=i or p['reference'] or p['vd'] or p['vq'] or p['latency']
                    or p['compute']>200 or p['angle']>16383 or p['limited'] not in (0,1)):
                raise ValueError('Calibration is not a fixed zero-reference record')
            if p['duty'] not in groups or not 0<=p['raw_u']<=4095 or not 0<=p['raw_v']<=4095:
                raise ValueError('Calibration field range')
            if i and ((p['sequence']-points[i-1]['sequence'])&0xffffffff!=1
                      or not 990<=(p['t']-points[i-1]['t'])&0xffffffff<=1010):
                raise ValueError('Calibration raw sequence gap')
            groups[p['duty']].append(p)
        if [p['duty'] for p in points]!=[d for d in CAL_DUTIES for _ in groups[d]]:
            raise ValueError('Calibration duty not in fixed ascending blocks')
        # 前三点各约20条；最后一点还承载期限余量样本，允许到26条，但后10ms窗口仍必须有10条。
        if any(not 17<=len(groups[d])<=22 for d in CAL_DUTIES[:-1]) or not 17<=len(groups[CAL_DUTIES[-1]])<=26:
            raise ValueError('Calibration point sample count')
        zero_u=header['sum_u']/512.0;zero_v=header['sum_v']/512.0
        windows=[]
        for index,duty in enumerate(CAL_DUTIES):
            low=index*CAL_POINT_US+CAL_SETTLE_US
            high=(index+1)*CAL_POINT_US
            subset=[p for p in groups[duty]
                    if low<=(0xffffffff&(p['t']-header['start']))<high]
            if len(subset)<8: raise ValueError('Calibration missing 10..20ms stable window')
            mean_u=sum(p['raw_u'] for p in subset)/len(subset)
            mean_v=sum(p['raw_v'] for p in subset)/len(subset)
            windows.append(dict(duty=duty,samples=len(subset),mean_u_count=round(mean_u,4),mean_v_count=round(mean_v,4),
                offset_u_count=round(mean_u-zero_u,4),offset_v_count=round(mean_v-zero_v,4),
                offset_u_mA=round((mean_u-zero_u)*NOMINAL_A_PER_COUNT*1000,3),
                offset_v_mA=round((mean_v-zero_v)*NOMINAL_A_PER_COUNT*1000,3)))
            if 'refmode' in subset[0]:
                observations=[p for p in subset if p['ref_valid'] and p['applied_ccr']==duty]
                win=windows[-1]
                win['shadow_observations']=len(observations)
                win['refmode']=refmode
                for ch in ('u','v'):
                    win['static_candidate_'+ch+'_mA']=round(win['offset_'+ch+'_mA']-61.5,3)
                    for key in ('ref','candidate'):
                        win[key+'_'+ch+'_mA']=(sum(p[key+'_'+ch+'_0p1mA'] for p in observations)
                                                /(10*len(observations)) if observations else None)
        return dict(status='CALIBRATION_COMPLETE',startup_benchmark='not_run_by_design' if header['bench']==0 else 'passed',refmode=refmode,adc_phase_us=250 if header['cfg']==0x40006 else 225,accepted=False,diagnostic_only=True,calibration_verified=False,
            configuration=header,points=len(points),windows=windows,
            maximum_abs_id_mA=max(abs(p['id']) for p in points),maximum_abs_iq_mA=max(abs(p['iq']) for p in points),
            note='M2: fit offset=b0+k*duty over the 10..20ms windows; mA uses nominal gain only',
            limits='Four-point equal-duty calibration, PI never applied; not absolute current calibration')
    return analyze(header,points)

def parse_trace(frame):
    """单帧解析：宽度、hex布局与CCITT-FALSE CRC；不猜测缺失字段。"""
    match=re.fullmatch(rb'P1T[0-5],(?:[0-9A-F]{8},)+[0-9A-F]{4}\r\n',frame)
    if not match:raise ValueError('trace frame format')
    parts=frame[:-2].split(b',');name=parts[0].decode();keys=TRACE_LAYOUT[name]
    if name=='P1T0' and int(parts[1],16)==2:keys=keys+['adc_phase_us']
    if len(parts)!=len(keys)+2:raise ValueError('trace width')
    if binascii.crc_hqx(frame[:-6],0xffff)!=int(parts[-1],16):raise ValueError('trace CRC')
    return {"format":name,**{key:int(value,16) for key,value in zip(keys,parts[1:-1])}}

def read_trace(frames):
    """按固定顺序验证一条原始记录块并返回判定。
    结构问题（缺帧、重复、错序、CRC、尾帧计数不符）抛异常且不补齐；
    物理不完整（恢复窗口未收满、溢出）只记录标志，由调用者决定是否接受。"""
    if not frames or frames[0]['format']!='P1T0':raise ValueError('trace missing header')
    header=frames[0];position=1
    if header['version']==2 and header.get('adc_phase_us') not in (225,250):raise ValueError('trace ADC phase')
    if header['version'] not in (1,2):raise ValueError('trace format version')
    configs=[]
    for _ in range(header['configs']):
        triple=[]
        for name in ('P1T2','P1T3','P1T4'):
            if position>=len(frames) or frames[position]['format']!=name:raise ValueError('trace config order')
            triple.append(frames[position]);position+=1
        if len({item['stage'] for item in triple})!=1 or triple[1]['read']!=triple[2]['read']:
            raise ValueError('trace config stage mismatch')
        configs.append(triple)
    stages=[item[0]['stage'] for item in configs]
    if stages!=sorted(stages) or len(set(stages))!=len(stages):raise ValueError('trace config duplicate stage')
    samples=[]
    for index in range(header['total']):
        if position>=len(frames) or frames[position]['format']!='P1T1':raise ValueError('trace sample order')
        sample=frames[position];position+=1
        if sample['index']!=index:raise ValueError('trace sample index')
        samples.append(sample)
    if position!=len(frames)-1 or frames[position]['format']!='P1T5':raise ValueError('trace missing tail')
    tail=frames[position]
    for key in ('total','pre','body'):
        if tail[key]!=header[key]:raise ValueError('trace tail count mismatch')
    if tail['actual']!=len(samples):raise ValueError('trace actual count mismatch')
    if tail['complete']!=header['complete'] or tail['overflow']!=header['overflow']:
        raise ValueError('trace completeness mismatch')
    if header['pre']+header['body']!=header['total']:raise ValueError('trace segment sum')
    for index,sample in enumerate(samples):
        if not 0<=sample['raw_u']<=4095 or not 0<=sample['raw_v']<=4095:raise ValueError('trace raw range')
        if sample['angle']>16383 or sample['tim1']>3600 or sample['tim2']>65535:raise ValueError('trace counter range')
        if sample['pins']>0x0f or sample['flags']>0x0f or sample['dir']>1 or sample['stage']>3:
            raise ValueError('trace field range')
        if not sample['completed']<=sample['before']<=sample['after']:raise ValueError('trace time order')
        if sample['after']-sample['before']>2 and not sample['flags']&FLAG_EDGE:
            raise ValueError('trace missing edge-uncertainty flag')
        in_pre=bool(sample['flags']&FLAG_PRE)
        if in_pre!=(index<header['pre']):raise ValueError('trace pre-action segment')
        if index and (samples[index-1]['flags']&FLAG_POST) and not sample['flags']&FLAG_POST:
            raise ValueError('trace post segment not contiguous')
        if sample['flags']&FLAG_POST and sample['stage']!=3:
            raise ValueError('trace recovery sample outside STOPPED stage')
        if index and not 0<(sample['sequence']-samples[index-1]['sequence'])&0xffffffff<0x80000000:
            raise ValueError('trace sequence not increasing')
        if index and not 0<(sample['completed']-samples[index-1]['completed'])&0xffffffff<=3000:
            raise ValueError('trace completion gap')
        if sample['stage']>=3 and (sample['pins']&0x8 or sample['pins']&0x7):
            raise ValueError('trace stopped sample still shows output')
    post=sum(1 for sample in samples if sample['flags']&FLAG_POST)
    if header['complete'] and post!=8:raise ValueError('trace complete without full recovery window')
    control=[item[0] for item in configs];timing=[item[1] for item in configs];gpio=[item[2] for item in configs]
    # IDLE在board_start_sampling之前记录，所以CEN=0是正确事实；只有动作阶段才要求计数器已运行。
    for entry in control:
        if entry['stage']<=2 and entry['cr1']&0x60!=0x60:raise ValueError('trace centre-aligned mode')
        if entry['stage']==0 and entry['cr1']&1:raise ValueError('trace IDLE recorded after counter start')
        if entry['stage'] in (1,2) and not entry['cr1']&1:raise ValueError('trace action without counter running')
        if entry['stage']<=2 and (entry['ccmr1']&0x808!=0x808 or not entry['ccmr2']&0x8):
            raise ValueError('trace preload enable')
        if entry['stage'] in (1,2) and not entry['bdtr']&0x8000:raise ValueError('trace MOE missing in action')
        if entry['stage'] in (0,3) and entry['bdtr']&0x8000:raise ValueError('trace MOE outside action')
    for entry in timing:
        # 启动相位必须与验收几何一致；停机阶段只记录实际值，被破坏的配置是证据而不是格式错误。
        if entry['stage']<=2 and (entry['psc'] or entry['arr']!=1800 or entry['rcr']!=39):
            raise ValueError('trace timer setup')
        # 四点标定从0%起步，旧零矢量块是900；两者都要求三相同值，不允许出现矢量。
        if entry['stage'] in (1,2) and len({entry['ccr1'],entry['ccr2'],entry['ccr3']})!=1:
            raise ValueError('trace unequal compare in action')
    for entry in gpio:
        if entry['stage'] in (1,2) and (entry['crh']&0xfff)!=0xaaa:raise ValueError('trace AF pins in action')
        if entry['stage'] in (0,3) and (entry['crh']&0xfff)!=0x222:raise ValueError('trace idle pins')
        if entry['stage']==1 and not entry['preload']:raise ValueError('trace stage1 must be preload only')
        if entry['stage']==2 and entry['preload']:raise ValueError('trace stage2 already effective')
    if header['frozen'] and header['trip']!=0xffffffff and not 0<=header['trip']<header['total']:
        raise ValueError('trace trip index outside block')
    # IRQ快照应落在采样触发之后；仅在距前/后切换沿有余量时用于核对相位。
    phase=header.get('adc_phase_us')
    usable=[s for s in samples if s['stage']==2 and s['flags']&FLAG_VALID and not s['flags']&FLAG_EDGE]
    consistent=None
    if phase and usable:
        consistent=all(phase<=s['tim2']<phase+12 for s in usable)
    return dict(phase_consistent=consistent,phase_samples=len(usable),header=header,configs=configs,samples=samples,tail=tail,post=post,
        complete=bool(header['complete']),overflow=bool(header['overflow']),frozen=bool(header['frozen']),
        trip_index=header['trip'],stages=stages)

def trace_reports(raw):
    """从一段串口导出里切出所有P1T*块；同一块内出现重复头帧即拒绝。"""
    blocks=[];current=[]
    for match in re.finditer(rb'P1T[0-5],[0-9A-F,]+\r?\n',raw):
        frame=match.group(0)
        if not frame.endswith(b'\r\n'):frame=frame[:-1]+b'\r\n' # 文本模式读取会折叠CRLF
        record=parse_trace(frame)
        if record['format']=='P1T0':
            if current:blocks.append(read_trace(current))
            current=[record]
        elif current:current.append(record)
        else:raise ValueError('trace sample without header')
    if current:blocks.append(read_trace(current))
    if not blocks:raise ValueError('trace no block')
    return blocks

def reports(raw):
    groups=[];header=None;points=[];trip=None;device=None;pending_device=None
    def finished():
        result=finish_block(header,points,trip)
        if device is not None:result['device_failure']=device
        return result
    for frame in re.findall(rb'P1(?:D[01]|E1|K1),[0-9A-F,]+\r?\n',raw):
        if not frame.endswith(b'\r\n'):frame=frame[:-1]+b'\r\n'
        if frame.startswith(b'P1K1,'):
            pending_device=parse_device(frame);continue
        record=parse(frame)
        if record['format']=='P1D0':
            if header is not None:groups.append(finished())
            device=pending_device;pending_device=None
            header=record if record['count'] or record['fault'] or record['reason'] in (5,6) else None
            points=[];trip=None
        elif header is not None:
            if record['format']=='P1E1':
                if trip is not None:raise ValueError('DQ duplicate first-trip record')
                trip=record
            else:points.append(record)
    if header is not None:groups.append(finished())
    if not groups:raise ValueError('DQ no action block')
    return groups
if __name__=='__main__':print(json.dumps(reports(Path(sys.argv[1]).read_bytes()),ensure_ascii=False,indent=2))
