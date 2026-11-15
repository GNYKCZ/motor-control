/** 阅读定位：PWM唯一所有者：写CCR只是预装，下一自然UEV才统一生效。REF提交绑定采样所在周期，加载确认绑定下一UEV；跨UEV三相写入、未知生效值或代次失配均拒绝。MOE清零只停止调制，不保证固定高EN功率桥高阻。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** 唯一PWM/引脚门控所有者；生成配置负责初始化，运行期无UG、无UDIS、无逐相HAL启动。
 * 所有事务有界，保存/恢复PRIMASK。MOE0只停止调制，不代表固定高EN的功率桥高阻。 */
#include "board_io.h"
#include "motor_runtime.h"
#include "main.h"
#include "board_config.h"
#include "current_loop.h"
#include "diag_trace.h"

static uint32_t pending_generation;
#if BOARD_DQ_CURRENT_LOOP
static uint32_t pending_current_sequence,pending_sample_us;
#endif
static unsigned pending_scan_step;
static uint16_t largest_tick, window_margin;
#if BOARD_DQ_VECTOR_DIAGNOSTIC
static uint16_t pending_cal_duty; /**< 已请求的点占空比tick，只在UEV安全窗口写入三路CCR。 */
static unsigned pending_cal_point;
static bool shadow_waiting;
static uint16_t shadow_loaded=UINT16_MAX,shadow_preloaded;
/* 返回同一代次最近已经确认自然UEV装入的值；漏处理更新事件时证据无效。 */
uint16_t board_ref_active_duty(uint32_t id)
{
    if(id!=pending_generation || !(TIM1->BDTR & TIM_BDTR_MOE)
        || (shadow_waiting && (TIM1->SR & TIM_SR_UIF))) {return UINT16_MAX;}
    return shadow_loaded;
}
#endif
#if BOARD_REF_CURRENT_LOOP
static board_pwm_ticks_t ref_loaded,ref_pending;
static bool ref_loaded_valid;
static uint32_t ref_loaded_event,ref_expected_event;
#endif
typedef enum {
    PWM_IDLE = 0,
    PWM_WAIT_ZERO_UPDATE = 1,
    PWM_WAIT_LOW_WINDOW = 2,
    PWM_WAIT_SCAN_UPDATE = 3,
    PWM_WAIT_START_UPDATE = 4,
    PWM_WAIT_CONTROL_UPDATE = 5,
    PWM_WAIT_CAL_WRITE = 6,
} pwm_phase_t;
static pwm_phase_t pending_phase;
static bool deadline_clock_ready;
static bool output_was_enabled; /**< 本代次是否真正开过MOE；Break会由硬件清位，不能用实时MOE判断停机阶段。 */
static bool stop_snapshot_needed; /**< 启动已发起但尚未通过校验：失败时也要留下停机配置快照。 */
#define PHASE_CHANNELS (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E)

#if BOARD_DQ_VECTOR_DIAGNOSTIC
/** 四点标定只接受板级批准的三相相同占空比；不能借标定入口改变矢量或相序。 */
static bool cal_duty_is_allowed(uint16_t duty)
{
    return duty==BOARD_DQ_CAL_DUTY_0 || duty==BOARD_DQ_CAL_DUTY_30
        || duty==BOARD_DQ_CAL_DUTY_50 || duty==BOARD_DQ_CAL_DUTY_70;
}
#endif

/** ADC注入相位运行时切换(225us低电平窗/250us高电平窗)；当前四点标定构建固定225us，
 * 不再由手势调用，接口保留给后续采样位置对照。只在输出关闭时调用；真实目标写TIM2 CCR2并回读校验。
 * 主机构建没有TIM2寄存器模型(pwm_model的CCR2与TIM1共用ID)，只验证相位选择逻辑。 */
bool board_set_adc_phase(uint16_t phase_us)
{
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    if (phase_us!=225u && phase_us!=250u) { return false; }
#if defined(__arm__) || defined(__ARM_ARCH)
    if ((TIM2->CR1 & TIM_CR1_CEN)==0u) { return false; }
    TIM2->CCR2=phase_us;
    TIM2->EGR=TIM_EGR_UG; /* 立即装载，避免等TIM2自身更新事件。 */
    return (uint16_t)TIM2->CCR2==phase_us;
#else
    return true;
#endif
#else
    (void)phase_us;
    return false;
#endif
}

bool board_set_cal_duty(uint16_t duty, uint32_t generation, unsigned point)
{
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    uint32_t mask=board_enter_critical();
    bool accepted=cal_duty_is_allowed(duty) && point<BOARD_DQ_CAL_POINTS
        && pending_phase==PWM_IDLE && generation==pending_generation
        && board_output_is_ready() && (TIM1->BDTR & TIM_BDTR_MOE)!=0u;
    if (accepted) {
        /* 只登记请求；三个CCR必须在下一次UEV之后的同一安全窗口内写入，见TIM1_UP_IRQHandler。 */
        pending_cal_duty=duty; pending_cal_point=point;
        pending_phase=PWM_WAIT_CAL_WRITE; TIM1->DIER |= TIM_DIER_UIE;
    }
    board_leave_critical(mask);
    return accepted;
#else
    (void)duty; (void)generation; (void)point;
    return false;
#endif
}

/** 阶段配置快照：寄存器在此读取后交给记录模块，记录本身不访问设备。
 * CCR是预装寄存器值；该阶段是否已装入有效比较值由ccr_is_preload单独标注。 */
#if BOARD_DQ_VECTOR_DIAGNOSTIC
static void record_config(unsigned stage,uint32_t generation,uint8_t ccr_is_preload)
{
    diag_config_t config;
    config.generation=generation;
    config.cr1=(uint16_t)TIM1->CR1;
    config.cr2=(uint16_t)TIM1->CR2;
    config.ccmr1=(uint16_t)TIM1->CCMR1;
    config.ccmr2=(uint16_t)TIM1->CCMR2;
    config.ccer=(uint16_t)TIM1->CCER;
    config.bdtr=(uint16_t)TIM1->BDTR;
    config.psc=(uint16_t)TIM1->PSC;
    config.arr=(uint16_t)TIM1->ARR;
    config.rcr=(uint16_t)TIM1->RCR;
    config.ccr1=(uint16_t)TIM1->CCR1;
    config.ccr2=(uint16_t)TIM1->CCR2;
    config.ccr3=(uint16_t)TIM1->CCR3;
    config.gpioa_crh=GPIOA->CRH;
    config.afio_mapr=AFIO->MAPR;
    config.gpioa_idr=GPIOA->IDR;
    config.read_us=board_get_time_us();
    config.stage=(uint8_t)stage;
    config.ccr_is_preload=ccr_is_preload;
    diag_trace_config(&config);
}
#else
/** 非固定零矢量诊断构建不付寄存器快照成本；调用点保持同一形状。 */
#define record_config(stage,generation,preload) ((void)(stage),(void)(generation),(void)(preload))
#endif

void board_disable_output(void)
{
    uint32_t mask=board_enter_critical();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    bool had_request=pending_phase!=PWM_IDLE || (TIM1->BDTR & TIM_BDTR_MOE)!=0u;
    bool was_outputting=output_was_enabled; /* Break已由硬件清MOE，只有软件标志能证明曾输出。 */
    bool was_starting=stop_snapshot_needed; /* 启动已发起但在校验阶段被拒：同样要留快照。 */
    output_was_enabled=false;
    stop_snapshot_needed=false;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
#if BOARD_REF_CURRENT_LOOP
    ref_loaded_valid=false;
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    shadow_waiting=false;shadow_loaded=UINT16_MAX;
#endif
    if (had_request && deadline_clock_ready) { motor_runtime_record_gate(false,board_get_time_us()); }
    uint32_t stopped_generation=pending_generation;
    pending_phase=PWM_IDLE;
    TIM1->DIER &= ~(TIM_DIER_UIE | TIM_DIER_CC4IE);
    /* CCxE仍保持idle低，先接管GPIO再关通道，避免AF无驱动窗口。 */
    GPIOA->BRR=GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    GPIOA->CRH=(GPIOA->CRH & ~0xfffu) | 0x222u;
    TIM1->CCER=0u;
    if ((had_request || was_outputting || was_starting) && deadline_clock_ready) {
        record_config(DIAG_STAGE_STOPPED,stopped_generation,1u);
    }
    board_leave_critical(mask);
}

void board_prepare_output_idle(void)
{
    TIM1->BDTR=(TIM1->BDTR & ~(TIM_BDTR_MOE | TIM_BDTR_AOE)) | TIM_BDTR_OSSI | TIM_BDTR_OSSR;
    TIM1->CCER=PHASE_CHANNELS; /* 三路OIS由CubeMX置低；此处MOE始终为0。 */
}

void board_initialize_output(void)
{
    output_was_enabled=false; /* 初始化不得沿用上一会话的“开过MOE”标志。 */
    stop_snapshot_needed=false;
    board_disable_output();
    TIM1->SR=~TIM_SR_BIF;
    TIM1->DIER |= TIM_DIER_BIE;
    TIM3->SR=0u;
    TIM3->CNT=0u;
    TIM3->DIER=0u;
    TIM3->CR1 |= TIM_CR1_CEN;
    deadline_clock_ready=true;
    record_config(DIAG_STAGE_IDLE,0u,0u); /* 启动初始化后的空闲配置基线。 */
}

bool board_output_is_ready(void)
{
    bool timing_ready;
#if BOARD_SINGLE_U
    timing_ready=TIM1->PSC==0u && TIM1->ARR==1800u && board_sampling_phase_is_ready();
#if BOARD_DQ_CURRENT_LOOP
    timing_ready=timing_ready && TIM1->RCR==39u && (TIM1->CR1 & TIM_CR1_CMS)==TIM_CR1_CMS
        && (TIM1->CCMR1 & (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE))==(TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)
        && (TIM1->CCMR2 & TIM_CCMR2_OC3PE)!=0u;
#endif
#else
    timing_ready=TIM1->PSC==9u && TIM1->ARR==1799u;
#endif
    return timing_ready && deadline_clock_ready && (GPIOB->IDR & GPIO_PIN_12)!=0u
        && (TIM1->SR & TIM_SR_BIF)==0u && (TIM1->CR1 & TIM_CR1_CEN)!=0u
        && (TIM1->BDTR & (TIM_BDTR_BKE | TIM_BDTR_OSSI | TIM_BDTR_OSSR | TIM_BDTR_AOE | TIM_BDTR_BKP))
            == (TIM_BDTR_BKE | TIM_BDTR_OSSI | TIM_BDTR_OSSR);
}

bool board_prepare_pulse(board_pwm_ticks_t ticks, uint32_t generation)
{
    /* 启动已发起：即使在本函数校验阶段被拒，后续停机也要留下能显示坏配置的快照。 */
    stop_snapshot_needed=true;
    uint32_t maximum=ticks.u;
    if (ticks.v>maximum) { maximum=ticks.v; }
    if (ticks.w>maximum) { maximum=ticks.w; }
    if (!board_output_is_ready() || ticks.margin_ticks==0u
        || maximum+2u*ticks.margin_ticks>=TIM1->ARR || TIM1->ARR!=(BOARD_SINGLE_U ? 1800u : 1799u)
#if BOARD_DQ_VECTOR_DIAGNOSTIC
        /* 四点标定从0%起步：预装的零比较值在首个UEV装入后才开MOE，不存在启动瞬态矢量。 */
        || (BOARD_SINGLE_U && (ticks.u!=BOARD_DQ_CAL_DUTY_0 || ticks.v!=BOARD_DQ_CAL_DUTY_0
            || ticks.w!=BOARD_DQ_CAL_DUTY_0 || ticks.margin_ticks!=144u))
#else
        || (BOARD_SINGLE_U && (ticks.u!=900u || ticks.v!=(BOARD_DQ_CURRENT_LOOP ? 900u : 0u) || ticks.w!=(BOARD_DQ_CURRENT_LOOP ? 900u : 0u) || ticks.margin_ticks!=144u))
#endif
        ) { return false; }
    stop_snapshot_needed=false; /* 这里的清场不是停机，不应产生STOPPED快照。 */
    board_disable_output();
    board_prepare_output_idle();
    TIM1->CCR1=BOARD_SINGLE_U ? 0u : ticks.u; TIM1->CCR2=BOARD_SINGLE_U ? 0u : ticks.v; TIM1->CCR3=BOARD_SINGLE_U ? 0u : ticks.w;
    largest_tick=(uint16_t)maximum; window_margin=ticks.margin_ticks;
    /* 在同一允许窗口的首个tick发比较事件，为IRQ进入/资格复核留出余量。
     * 不改变窗口边界；迟到仍拒绝，本次请求不等下一圈重试。 */
    TIM1->CCR4=maximum+ticks.margin_ticks+1u;
    pending_generation=generation;
    /* 写入间自然UEV可出现：MOE0。清旧UIF后只认下一次UEV，确保全部预装值已转移。 */
    TIM1->SR=~TIM_SR_UIF;
    pending_phase=PWM_WAIT_ZERO_UPDATE;
    GPIOA->CRH=(GPIOA->CRH & ~0xfffu) | 0xaaau; /* 三路2MHz AF；此刻idle低。 */
    TIM1->DIER |= TIM_DIER_UIE;
    return true;
}

bool board_update_scan_point(board_pwm_ticks_t ticks, uint32_t generation, unsigned step)
{
    if (BOARD_SINGLE_U) { board_disable_output(); return false; }
    /* 调用者已持runtime锁。影子寄存器不同步写不是原子提交：检测写间UEV，不能洗掉标志。 */
    uint32_t high=(ticks.u==60u)+(ticks.v==60u)+(ticks.w==60u);
    if ((BOARD_ALIGNMENT_MODE && (step!=1u || ticks.u!=60u || ticks.v!=0u || ticks.w!=0u))
        || step==0u || step>=BOARD_SEQUENCE_POINTS || pending_phase!=PWM_IDLE || generation!=pending_generation
        || (ticks.u!=0u && ticks.u!=60u) || (ticks.v!=0u && ticks.v!=60u)
        || (ticks.w!=0u && ticks.w!=60u) || high==0u || high==3u
        || !board_output_is_ready() || !(TIM1->BDTR & TIM_BDTR_MOE)
        || TIM1->CNT<=494u) { board_disable_output(); return false; }
    uint32_t began=board_get_time_us();
    TIM1->SR=~TIM_SR_UIF;
    TIM1->CCR1=ticks.u; TIM1->CCR2=ticks.v; TIM1->CCR3=ticks.w;
    if ((TIM1->SR & TIM_SR_UIF)!=0u || TIM1->CNT<=494u
        || board_get_time_us()-began>=50u || !board_output_is_ready() || !(TIM1->BDTR & TIM_BDTR_MOE)) {
        board_disable_output(); return false;
    }
    pending_scan_step=step; pending_phase=PWM_WAIT_SCAN_UPDATE;
    TIM1->DIER |= TIM_DIER_UIE;
    return true;
}

/** 自然UEV硬件已完成加载后进入。pending_phase区分启动零值、启动900、控制更新和历史扫描；REF确认预期下一UEV并调用current_loop_applied，失败撤MOE后记录P1K。 */
void TIM1_UP_IRQHandler(void)
{
    uint32_t mask=board_enter_critical();
    if ((TIM1->SR & TIM_SR_UIF)!=0u && (TIM1->DIER & TIM_DIER_UIE)!=0u) {
        TIM1->SR=~TIM_SR_UIF;
        TIM1->DIER &= ~TIM_DIER_UIE;
#if BOARD_SINGLE_U
#if BOARD_DQ_CURRENT_LOOP
#if BOARD_DQ_VECTOR_DIAGNOSTIC
        if(shadow_waiting){shadow_loaded=shadow_preloaded;shadow_waiting=false;}
#endif
        if (pending_phase==PWM_WAIT_CONTROL_UPDATE) {
#if BOARD_REF_CURRENT_LOOP
            ref_loaded=ref_pending;ref_loaded_valid=true;
#endif
            uint32_t event=0u;
            unsigned why=21u;
            if (!board_get_update_time_us(&event) || (why=22u,!board_output_is_ready()) || (why=23u,!(TIM1->BDTR & TIM_BDTR_MOE))
                || (why=24u,!motor_runtime_current_is_active(pending_generation))
#if BOARD_REF_CURRENT_LOOP
                || (why=26u,(int32_t)(event-ref_expected_event)<-4 || (int32_t)(event-ref_expected_event)>4)
#else
                || (why=25u,event-pending_sample_us<740u) || (why=26u,event-pending_sample_us>810u)
#endif
                || (why=27u,!current_loop_applied(pending_generation,pending_current_sequence,event))) {
                uint32_t seq=pending_current_sequence,age=why==21u ? board_update_reject_detail() : event-pending_sample_us;
                board_disable_output();current_loop_device_failure(why,seq,event,age);
                motor_runtime_latch_fault(MOTOR_FAULT_DEVICE);
            } else {
#if BOARD_REF_CURRENT_LOOP
                ref_loaded_event=event;
#endif
                pending_phase=PWM_IDLE;
            }
        } else
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
        /* 四点切换：刚过UEV写三路相同预装，下一UEV统一装入；若写入期间跨了UEV，
         * 三相可能一新一旧，立即停机而不是让短暂电压矢量继续。CNT余量16.7us，
         * 覆盖ADC/定时器中断抢占；真正的跨UEV仍由写后UIF检测兜底。 */
        if (pending_phase==PWM_WAIT_CAL_WRITE) {
            bool window_ok=pending_cal_point<BOARD_DQ_CAL_POINTS && cal_duty_is_allowed(pending_cal_duty)
                && board_output_is_ready() && (TIM1->BDTR & TIM_BDTR_MOE)!=0u
                && motor_runtime_current_is_active(pending_generation) && TIM1->CNT<=1200u;
            if (window_ok) {
                TIM1->CCR1=pending_cal_duty;TIM1->CCR2=pending_cal_duty;TIM1->CCR3=pending_cal_duty;
            }
            if (!window_ok || (TIM1->SR & TIM_SR_UIF)!=0u) {
#if BOARD_DQ_CURRENT_LOOP
                board_disable_output();current_loop_device_failure(40u,0u,0u,0u);
#endif
                motor_runtime_latch_fault(MOTOR_FAULT_DEVICE);
            } else {
                pending_phase=PWM_IDLE;shadow_preloaded=pending_cal_duty;shadow_waiting=true;
                TIM1->DIER |= TIM_DIER_UIE; /* 仅观察下一自然UEV，输出事务仍用原代次。 */
            }
        } else
#endif
        if (pending_phase==PWM_WAIT_ZERO_UPDATE || pending_phase==PWM_WAIT_START_UPDATE) {
            uint32_t event_us=0u;
            if (!board_get_update_time_us(&event_us) || !board_output_is_ready()
                || !motor_runtime_start_is_valid_at(pending_generation,board_get_time_us_locked())) {
#if BOARD_DQ_CURRENT_LOOP
                board_disable_output();current_loop_device_failure(41u,0u,0u,0u);
#endif
                motor_runtime_latch_fault((motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_TIME));
            } else if (pending_phase==PWM_WAIT_ZERO_UPDATE) {
                /* 三路有效CCR已由本次UEV统一装入0。此时使能无励磁，再排下次硬件提交。 */
                TIM1->BDTR |= TIM_BDTR_MOE;
                output_was_enabled=true;
                if (!board_output_is_ready() || !(TIM1->BDTR & TIM_BDTR_MOE)) {
#if BOARD_DQ_CURRENT_LOOP
                    board_disable_output();current_loop_device_failure(42u,0u,0u,0u);
#endif
                    motor_runtime_latch_fault(MOTOR_FAULT_DEVICE);
                } else {
#if BOARD_DQ_VECTOR_DIAGNOSTIC
                    /* 四点标定的第一点是0%：预装零比较值，下一UEV统一装入，三相同值无中间矢量。 */
                    TIM1->CCR1=BOARD_DQ_CAL_DUTY_0;
#else
                    TIM1->CCR1=900u;
#if BOARD_DQ_CURRENT_LOOP
                    TIM1->CCR2=900u;TIM1->CCR3=900u; /* 启动为三路50%零电压矢量。 */
#endif
#endif
                    uint32_t checked_event=0u;
                    if (!board_get_update_time_us(&checked_event) || (TIM1->SR & TIM_SR_UIF)!=0u
                        || (int32_t)(checked_event-event_us)>4 || (int32_t)(checked_event-event_us)<-4) {
#if BOARD_DQ_CURRENT_LOOP
                        board_disable_output();current_loop_device_failure(43u,0u,0u,0u);
#endif
                        motor_runtime_latch_fault((motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_TIME));
                    } else { pending_phase=PWM_WAIT_START_UPDATE; TIM1->DIER |= TIM_DIER_UIE;
                        record_config(DIAG_STAGE_ZERO,pending_generation,1u); }
                }
            } else {
                uint32_t now=board_get_time_us_locked();
                if (!(TIM1->BDTR & TIM_BDTR_MOE) || !motor_runtime_commit_output_at(pending_generation,now)) {
#if BOARD_DQ_CURRENT_LOOP
                    board_disable_output();current_loop_device_failure(44u,0u,0u,0u);
#endif
                    motor_runtime_latch_fault((motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_INPUT));
                } else {
                    pending_phase=PWM_IDLE;
                    motor_runtime_record_gate(true,event_us); /* 实际励磁UEV时标，而非迟到IRQ时刻。 */
#if BOARD_REF_CURRENT_LOOP
                    ref_loaded.u=ref_loaded.v=ref_loaded.w=900u;ref_loaded.margin_ticks=144u;ref_loaded_valid=true;ref_loaded_event=event_us;
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
                    shadow_loaded=BOARD_DQ_CAL_DUTY_0;
#endif
                    record_config(DIAG_STAGE_FIFTY,pending_generation,0u); /* 本次UEV已装入第一点0%。 */
                }
            }
        }
#else
        if (BOARD_SCAN_ENABLED && pending_phase==PWM_WAIT_SCAN_UPDATE) {
            pending_phase=PWM_IDLE;
            if (!board_output_is_ready() || !(TIM1->BDTR & TIM_BDTR_MOE)
                || !motor_runtime_commit_scan_point(pending_generation,pending_scan_step,board_get_time_us())) {
                motor_runtime_latch_fault(MOTOR_FAULT_CALIBRATION);
            }
        } else if (pending_phase==PWM_WAIT_ZERO_UPDATE) {
            pending_phase=PWM_WAIT_LOW_WINDOW;
            TIM1->SR=~TIM_SR_CC4IF;
            TIM1->DIER |= TIM_DIER_CC4IE;
        }
#endif
    }
    board_leave_critical(mask);
}

/** 开门前后均要求上数共同低窗，余量来自profile；迟到直接拒绝，不等待或重试。 */
#if !BOARD_SINGLE_U
static bool in_start_window(void)
{
    return (TIM1->CR1 & TIM_CR1_DIR)==0u && TIM1->CNT>largest_tick+window_margin
        && TIM1->CNT+window_margin<TIM1->ARR;
}
#endif
void TIM1_CC_IRQHandler(void)
{
    uint32_t mask=board_enter_critical();
    if ((TIM1->SR & TIM_SR_CC4IF)!=0u && (TIM1->DIER & TIM_DIER_CC4IE)!=0u) {
        TIM1->SR=~TIM_SR_CC4IF;
        TIM1->DIER &= ~TIM_DIER_CC4IE;
        if (pending_phase==PWM_WAIT_LOW_WINDOW) {
            pending_phase=PWM_IDLE;
#if BOARD_SINGLE_U
            /* 单U不使用CC4软件开门；仅由自然UEV提交，陈旧CC4不能启动。 */
#if BOARD_DQ_CURRENT_LOOP
            board_disable_output();current_loop_device_failure(45u,0u,0u,0u);
#endif
            motor_runtime_latch_fault(MOTOR_FAULT_DEVICE);
#else
            uint32_t transaction_started=board_get_time_us();
            motor_fault_t reject=MOTOR_FAULT_DEVICE;
            /* 逗号表达式只标记当前检查阶段，保持原有短路顺序；不增加寄存器读取。 */
            if (board_output_is_ready()
                && (reject=(motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_WINDOW),in_start_window())
                && (reject=(motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_INPUT),motor_runtime_commit_output(pending_generation))
                && (reject=(motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_WINDOW),in_start_window())
                && (reject=(motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_TIME),!motor_runtime_output_deadline_reached(board_get_time_us()))
                && (!BOARD_SINGLE_U || board_get_time_us()-transaction_started<8u)) {
                TIM1->BDTR |= TIM_BDTR_MOE;
                uint32_t opened_us=board_get_time_us();
                motor_runtime_record_gate(true,opened_us);
                /* 短Break可能发生在最终检查与MOE写之间，低窗内再次检查，禁止陈旧事务重开。 */
                bool invalid_driver=!board_output_is_ready();
                bool invalid_window=invalid_driver || !in_start_window()
                    || (BOARD_SINGLE_U && board_get_time_us()-transaction_started>=8u);
                uint32_t checked_us=board_get_time_us();
                bool expired=motor_runtime_output_deadline_reached(checked_us);
                if (expired || invalid_window) {
                    /* 先清MOE，避免状态清理/时标记录挤占共同低窗。 */
                    TIM1->BDTR &= ~TIM_BDTR_MOE;
                    motor_runtime_record_gate(false,board_get_time_us());
                }
                if (expired) {
                    motor_runtime_check_deadline(checked_us);
                } else if (invalid_window) {
#if BOARD_DQ_CURRENT_LOOP
                    board_disable_output();current_loop_device_failure(46u,0u,0u,0u);
#endif
                    motor_runtime_latch_fault(invalid_driver ? MOTOR_FAULT_DEVICE
                        : (motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_WINDOW));
                }
            } else { motor_runtime_latch_fault(reject); }
#endif
        }
    }
    board_leave_critical(mask);
}

void TIM1_BRK_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_BIF)!=0u) {
#if BOARD_DQ_CURRENT_LOOP
        board_disable_output();current_loop_device_failure(31u,0u,0u,0u);
#endif
        motor_runtime_latch_fault(MOTOR_FAULT_DEVICE); /* 先停再清已处理的BIF，不恢复MOE。 */
        TIM1->DIER &= ~TIM_DIER_BIE; /* 故障锁存，无需反复服务持续低电平；BKE仍有效。 */
        TIM1->SR=~TIM_SR_BIF;
    }
}

void board_cancel_deadline(void)
{
    if (deadline_clock_ready) { TIM3->DIER &= ~TIM_DIER_CC1IE; }
}

bool board_schedule_deadline(uint32_t deadline_us)
{
    if (!deadline_clock_ready) { return false; }
    uint32_t now=board_get_time_us();
    uint32_t remaining=deadline_us-now;
    if (remaining==0u || remaining>=0x80000000u) { return false; }
    if (remaining>65535u) { remaining=65535u; }
    TIM3->DIER &= ~TIM_DIER_CC1IE;
    TIM3->SR=~TIM_SR_CC1IF;
    TIM3->CCR1=(TIM3->CNT+remaining)&65535u;
    TIM3->DIER |= TIM_DIER_CC1IE;
    /* 系统调用/IRQ屏蔽期间比较点已越过时不能等下一圈。 */
    if (board_get_time_us()-now>=remaining) { board_cancel_deadline(); return false; }
    return true;
}

void TIM3_IRQHandler(void)
{
    if ((TIM3->SR & TIM_SR_CC1IF)!=0u && (TIM3->DIER & TIM_DIER_CC1IE)!=0u) {
        TIM3->SR=~TIM_SR_CC1IF;
        motor_runtime_check_deadline(board_get_time_us());
    }
}

#if BOARD_DQ_CURRENT_LOOP
bool board_ref_current_ticks(uint32_t id,board_pwm_ticks_t *ticks)
{
#if BOARD_REF_CURRENT_LOOP
    if(!ticks || !ref_loaded_valid || id!=pending_generation || !(TIM1->BDTR & TIM_BDTR_MOE)
        || (pending_phase==PWM_WAIT_CONTROL_UPDATE && (TIM1->SR & TIM_SR_UIF)))return false;
    *ticks=ref_loaded;return true;
#else
    (void)id;(void)ticks;return false;
#endif
}
/** PendSV持锁调用。先查代次/完整样本和源UEV身份，再写三相预装；写后只检查真实UIF/配置/MOE。这里成功仅表示等待加载，绝不提前提交PI状态。 */
bool board_submit_current(board_pwm_ticks_t ticks,uint32_t generation,uint32_t sequence,uint32_t sample_us)
{
    uint32_t event=0u;uint32_t began=board_get_time_us_locked();
    /* REF按采样周期配对，在本次自然UEV周期内写入；旧模式保留225..500/20us检查。
     * 三个APB写无等待/调用，真实跨UEV时UIF立即拒绝，不允许部分新旧CCR继续。 */
    /* 逗号赋值只记录首个失败条件；检查顺序和读取次数与原路径一致。 */
    unsigned why=1u;
    if (pending_phase != PWM_IDLE || (why=2u,generation!=pending_generation) || (why=3u,!board_output_is_ready())
        || (why=4u,!(TIM1->BDTR & TIM_BDTR_MOE)) || (why=5u,!motor_runtime_current_sample_matches(generation,sequence,sample_us))
        || (why=6u,!board_get_update_time_us(&event))
#if BOARD_REF_CURRENT_LOOP
        /* 时间用于周期身份：不能拿跨下一UEV的旧样本提交到更后一拍。 */
        || (why=8u,(int32_t)(event-ref_loaded_event)<-4 || (int32_t)(event-ref_loaded_event)>4
            || sample_us-event>=1000u)
#else
        || (why=7u,began-event<225u) || (why=8u,began-event>500u) || (why=9u,began-sample_us>450u)
#endif
        || (why=10u,ticks.u<BOARD_DQ_CCR_MIN || ticks.u>BOARD_DQ_CCR_MAX || ticks.v<BOARD_DQ_CCR_MIN || ticks.v>BOARD_DQ_CCR_MAX
        || ticks.w<BOARD_DQ_CCR_MIN || ticks.w>BOARD_DQ_CCR_MAX)) {
        uint32_t detail=why==6u ? board_update_reject_detail() : (why==1u ? (uint32_t)pending_phase : (why==10u ? ((uint32_t)ticks.u<<16)|ticks.v : began-event));
        board_disable_output();current_loop_device_failure(why,sequence,began,detail);return false;
    }
#if !BOARD_REF_CURRENT_LOOP
    TIM1->SR=~TIM_SR_UIF;
#endif
    /* REF不得清掉快照之后可能新出现的UIF；写后标志必须覆盖整个提交事务。 */
    TIM1->CCR1=ticks.u;TIM1->CCR2=ticks.v;TIM1->CCR3=ticks.w;
    uint32_t write_us=0u;why=11u;
    if ((TIM1->SR & TIM_SR_UIF)
#if !BOARD_REF_CURRENT_LOOP
        || (why=12u,(write_us=board_get_time_us_locked()-began)>20u)
#endif
        || (why=13u,!board_output_is_ready()) || (why=14u,!(TIM1->BDTR & TIM_BDTR_MOE))) {
        board_disable_output();current_loop_device_failure(why,sequence,began,write_us);return false;
    }
#if BOARD_REF_CURRENT_LOOP
    ref_pending=ticks;ref_expected_event=event+1000u;
#endif
    pending_current_sequence=sequence;pending_sample_us=sample_us;pending_phase=PWM_WAIT_CONTROL_UPDATE;TIM1->DIER |= TIM_DIER_UIE;
    return true;
}
#endif
