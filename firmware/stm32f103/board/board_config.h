/** 阅读定位：编译期实验边界的唯一集中入口：ARM默认REF Q20电流试验、ADC250、一次250ms；host默认保持历史零参考以隔离回归。常量不等于硬件额定或已验证保护，变更物理边界需单独授权。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** 本批固定参数：来自板卡连接、STM32 配置和 MT6701 协议；配置值不等于实测值。
 * 输入：编译期常量；输出：board、runtime、测试共用同一约束；不持有动态状态。 */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#define BOARD_FIRMWARE_VERSION "08-10-08" /**< 2026-12-08 10:08，Asia/Shanghai；固件变更时更新。 */
#if defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 3
/* 12 V 母线下 5 V 圆限幅，PWM 比较值以 900 为中心。 */
#define BOARD_DQ_CCR_MIN 250u
#define BOARD_DQ_CCR_MAX 1550u
#elif defined(JOINT_PI_CURRENT_TEST) && JOINT_PI_CURRENT_TEST == 2
/* 载波中心采样，1.8 V 圆限幅在 12 V 母线下对应 CCR 666..1134。 */
#define BOARD_DQ_CCR_MIN 666u
#define BOARD_DQ_CCR_MAX 1134u
#elif defined(BOARD_DQ_REFERENCE_MA) && BOARD_DQ_REFERENCE_MA == 60
/* 0.69 V 圆限幅对应 CCR 810..990。 */
#define BOARD_DQ_CCR_MIN 810u
#define BOARD_DQ_CCR_MAX 990u
#else
#define BOARD_DQ_CCR_MIN 848u
#define BOARD_DQ_CCR_MAX 952u
#endif
#define BOARD_DEVICE_TIME_HZ 1000000u       /**< 设备时间：每 tick 为 1 us。 */
#define BOARD_SAMPLING_PROFILE_ID 0x00030001u /**< 20kHz PWM、175us SSI/225us ADC、1kHz原始流；单U400ms配置。 */
/* ARM 默认使用 REF 电流闭环。历史 host 夹具显式选择构建模式。 */
#ifndef BOARD_DQ_CURRENT_LOOP
#if defined(__arm__) || defined(__ARM_ARCH)
#define BOARD_DQ_CURRENT_LOOP 1
#else
#define BOARD_DQ_CURRENT_LOOP 0
#endif
#endif
#ifndef BOARD_DQ_VECTOR_DIAGNOSTIC
#define BOARD_DQ_VECTOR_DIAGNOSTIC 0
#endif
#ifndef BOARD_REF_CURRENT_LOOP
#if defined(__arm__) || defined(__ARM_ARCH)
#define BOARD_REF_CURRENT_LOOP (BOARD_DQ_CURRENT_LOOP && !BOARD_DQ_VECTOR_DIAGNOSTIC)
#else
#define BOARD_REF_CURRENT_LOOP 0
#endif
#endif
/* 默认只构建电流环。速度模式显式启用，位置模式自动接入速度环。 */
#ifndef BOARD_POSITION_LOOP
#define BOARD_POSITION_LOOP 0
#endif
#ifndef BOARD_SPEED_LOOP
#define BOARD_SPEED_LOOP BOARD_POSITION_LOOP
#endif
/* 正式 Keil 目标选择轨迹实验。未声明此宏的既有构建仍使用原试验。 */
#ifndef BOARD_JOINT_MODE
#define BOARD_JOINT_MODE 0
#endif
#ifndef BOARD_CURRENT_FRF_HZ
#define BOARD_CURRENT_FRF_HZ 0
#endif
#ifndef BOARD_JOINT_COGGING
#define BOARD_JOINT_COGGING 0 /* 1：扫角采集，2：同轨迹应用已辨识的补偿表。 */
#endif
#if BOARD_CURRENT_FRF_HZ != 0 && BOARD_CURRENT_FRF_HZ != 20 && BOARD_CURRENT_FRF_HZ != 40 \
    && BOARD_CURRENT_FRF_HZ != 100
#error "Current frequency experiment supports 20, 40, or 100 Hz"
#endif
#if BOARD_CURRENT_FRF_HZ && (!BOARD_REF_CURRENT_LOOP || BOARD_JOINT_MODE || BOARD_SPEED_LOOP)
#error "Current frequency experiment requires exclusive REF FOC"
#endif
#ifndef BOARD_JOINT_ESO
#define BOARD_JOINT_ESO 2
#endif
#ifndef BOARD_JOINT_PULSE
#define BOARD_JOINT_PULSE 0 /**< 0 无扰动，1 正脉冲，2 负脉冲。 */
#endif
#ifndef BOARD_JOINT_BOUNDARY
#define BOARD_JOINT_BOUNDARY 0 /**< 仅用于无扰动 MPC 的独立制动工况。 */
#endif
#if BOARD_JOINT_COGGING < 0 || BOARD_JOINT_COGGING > 2 || \
    (BOARD_JOINT_COGGING && (BOARD_JOINT_MODE != 1 || BOARD_JOINT_PULSE || BOARD_JOINT_BOUNDARY))
#error "Cogging experiment requires cascaded PI and no injected disturbance or boundary profile"
#endif
#if BOARD_JOINT_MODE < 0 || BOARD_JOINT_MODE > 3 || BOARD_JOINT_ESO < 1 || BOARD_JOINT_ESO > 3 \
    || BOARD_JOINT_PULSE < 0 || BOARD_JOINT_PULSE > 2 \
    || (BOARD_JOINT_BOUNDARY != 0 && BOARD_JOINT_BOUNDARY != 1) \
    || (BOARD_JOINT_BOUNDARY && (BOARD_JOINT_MODE != 3 || BOARD_JOINT_PULSE != 0))
#error "Unsupported joint experiment configuration"
#endif
#if BOARD_JOINT_MODE && (!BOARD_REF_CURRENT_LOOP || BOARD_SPEED_LOOP)
#error "Joint experiment requires REF FOC and exclusive ownership of the outer loop"
#endif
#if defined(JOINT_PI_CURRENT_TEST) && (JOINT_PI_CURRENT_TEST < 0 || JOINT_PI_CURRENT_TEST > 3 || \
    (JOINT_PI_CURRENT_TEST && (BOARD_JOINT_MODE != 1 || BOARD_JOINT_PULSE || BOARD_JOINT_COGGING)))
#error "Joint current comparison requires cascaded PI without disturbance or cogging injection"
#endif
#if BOARD_JOINT_MODE
#include "joint_control.h"
#endif
#if BOARD_POSITION_LOOP && !BOARD_SPEED_LOOP
#error "Position loop requires the speed loop"
#endif
#if defined(BOARD_DQ_REFERENCE_MA) && BOARD_DQ_REFERENCE_MA == 60
#define BOARD_DQ_POSITION_LIMIT_COUNT 4096 /**< 空载电流换向试验，机械角 ±90°。 */
#elif JOINT_PI_CURRENT_TEST == 3
#define BOARD_DQ_POSITION_LIMIT_COUNT 683 /**< 关节轨迹试验，约 ±15°。 */
#else
#define BOARD_DQ_POSITION_LIMIT_COUNT 256
#endif
#if BOARD_JOINT_MODE
#define BOARD_DQ_ACTION_US JOINT_ACTION_US
#else
#define BOARD_DQ_ACTION_US 250000u
#endif
#define BOARD_DQ_RAMP_US 25000u
#if BOARD_POSITION_LOOP
#define BOARD_POSITION_TARGET_COUNT 96   /**< 相对动作起点，14bit机械计数，约+2.11度。 */
#define BOARD_POSITION_KP_PER_S 10.0f    /**< 位置误差rad -> 速度rad/s，初始参数。 */
#if BOARD_POSITION_TARGET_COUNT <= 0 || BOARD_POSITION_TARGET_COUNT >= BOARD_DQ_POSITION_LIMIT_COUNT
#error "Position step must fit within the existing movement limit"
#endif
#endif
#define BOARD_SPEED_TARGET_MRAD_S 300
#define BOARD_SPEED_IQ_LIMIT_A 0.020f
#define BOARD_SPEED_KP_A_PER_RAD_S 0.050f
#define BOARD_SPEED_KI_A_PER_RAD 0.0f /* 首次上板验证方向和 P 响应，积分初始为零。 */
#ifndef BOARD_DQ_REFERENCE_MA
#if (defined(__arm__) || defined(__ARM_ARCH)) && BOARD_REF_CURRENT_LOOP && !BOARD_SPEED_LOOP && !BOARD_JOINT_MODE && !BOARD_CURRENT_FRF_HZ
#define BOARD_DQ_REFERENCE_MA 20
#else
#define BOARD_DQ_REFERENCE_MA 0
#endif
#endif
/* 无额外宏的 Q20 构建使用 Ki=300 候选。显式 Kp 继续构建原来 Ki=150 的对照。 */
#ifndef BOARD_REF_KI
#if (defined(__arm__) || defined(__ARM_ARCH)) && BOARD_REF_CURRENT_LOOP && BOARD_DQ_REFERENCE_MA == 20 && !defined(BOARD_REF_KP_MILLI)
#define BOARD_REF_KI 300
#else
#define BOARD_REF_KI 150
#endif
#endif
#ifndef BOARD_REF_KP_MILLI
#define BOARD_REF_KP_MILLI 500
#endif
#if BOARD_REF_KP_MILLI != 500 && BOARD_REF_KP_MILLI != 1000
#error "Unsupported Kp comparison"
#endif
#if BOARD_SPEED_LOOP && (!BOARD_REF_CURRENT_LOOP || BOARD_DQ_REFERENCE_MA != 0)
#error "Speed experiment requires REF feedback and no fixed current reference"
#endif
#if BOARD_JOINT_MODE && (BOARD_DQ_REFERENCE_MA != 0 || BOARD_REF_KI != 150 || BOARD_REF_KP_MILLI != 500)
#error "Joint experiment requires the shared zero-fixed-reference Kp=0.5 Ki=150 current loop"
#endif
#if BOARD_REF_KI != 150 && (!BOARD_REF_CURRENT_LOOP || BOARD_SPEED_LOOP || BOARD_REF_KP_MILLI != 500 \
    || !((BOARD_REF_KI == 250 && (BOARD_DQ_REFERENCE_MA == 20 || BOARD_DQ_REFERENCE_MA == 60)) \
         || (BOARD_REF_KI == 300 && BOARD_DQ_REFERENCE_MA == 20) \
         || (BOARD_REF_KI == 500 && BOARD_DQ_REFERENCE_MA == 60)))
#error "Unsupported Ki for fixed current experiment"
#endif
#if BOARD_DQ_REFERENCE_MA == 60 && BOARD_REF_KI != 250 && BOARD_REF_KI != 500
#error "Q60 reversal requires a defined comparison gain"
#endif
#if BOARD_CURRENT_FRF_HZ && (BOARD_DQ_REFERENCE_MA != 0 || BOARD_REF_KI != 150 || BOARD_REF_KP_MILLI != 500)
#error "Current frequency experiment requires the common Kp=0.5 Ki=150 current regulator"
#endif
#if BOARD_CURRENT_FRF_HZ
#define BOARD_DQ_PROFILE_ID (0x00040400u + BOARD_CURRENT_FRF_HZ)
#elif BOARD_JOINT_COGGING
#define BOARD_DQ_PROFILE_ID (0x00040300u + BOARD_JOINT_COGGING)
#elif JOINT_PI_CURRENT_TEST == 3
#define BOARD_DQ_PROFILE_ID 0x00040504u
#elif JOINT_PI_CURRENT_TEST
#define BOARD_DQ_PROFILE_ID (0x00040500u + JOINT_PI_CURRENT_TEST)
#elif BOARD_JOINT_MODE
#define BOARD_DQ_PROFILE_ID (0x00040200u + 0x10u * BOARD_JOINT_BOUNDARY + BOARD_JOINT_MODE)
#elif BOARD_POSITION_LOOP
#define BOARD_DQ_PROFILE_ID 0x0004000Cu
#elif BOARD_SPEED_LOOP
#define BOARD_DQ_PROFILE_ID 0x0004000Au
#elif BOARD_DQ_VECTOR_DIAGNOSTIC
#define BOARD_DQ_PROFILE_ID 0x00040005u
#elif BOARD_REF_CURRENT_LOOP && BOARD_DQ_REFERENCE_MA == 20 && BOARD_REF_KI == 300
#define BOARD_DQ_PROFILE_ID 0x0004000Bu
#elif BOARD_REF_CURRENT_LOOP && BOARD_DQ_REFERENCE_MA == 20 && BOARD_REF_KI == 250
#define BOARD_DQ_PROFILE_ID 0x0004000Du
#elif BOARD_REF_CURRENT_LOOP && BOARD_DQ_REFERENCE_MA == 60
#define BOARD_DQ_PROFILE_ID (BOARD_REF_KI == 500 ? 0x0004000Fu : 0x0004000Eu)
#elif BOARD_REF_CURRENT_LOOP && BOARD_DQ_REFERENCE_MA == 20
#define BOARD_DQ_PROFILE_ID (BOARD_REF_KP_MILLI==1000 ? 0x00040009u : 0x00040008u)
#elif BOARD_REF_CURRENT_LOOP
#define BOARD_DQ_PROFILE_ID 0x00040007u
#else
#define BOARD_DQ_PROFILE_ID 0x00040001u
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC && (!BOARD_DQ_CURRENT_LOOP || BOARD_DQ_REFERENCE_MA != 0)
#error "Fixed zero-vector diagnosis requires DQ infrastructure and zero reference"
#endif
#if BOARD_REF_CURRENT_LOOP && (!BOARD_DQ_CURRENT_LOOP || BOARD_DQ_VECTOR_DIAGNOSTIC || \
    (BOARD_DQ_REFERENCE_MA != 0 && BOARD_DQ_REFERENCE_MA != 20 && BOARD_DQ_REFERENCE_MA != 60))
#error "REF feedback requires DQ infrastructure, no vector diagnostic and a supported reference"
#endif
#if !BOARD_REF_CURRENT_LOOP && BOARD_DQ_REFERENCE_MA != 0 && BOARD_DQ_REFERENCE_MA != 40 && BOARD_DQ_REFERENCE_MA != -40
#error "Only zero or separately arranged +/-40mA fixed experiments are supported"
#endif
/* Issue #26 的 M2 标定：三相同占空比四点 0/30/50/70%，每点 20ms，只取后 10ms 均值。
 * 0% 使三相低侧同时导通，是制动状态，标定期间电机必须保持静止；100% 不选，
 * 避免高侧长时间导通让自举电容掉电，把驱动异常混入测量偏移。
 * 选点依据为实测偏移随共模单调：0%≈0、50%≈60mA、70%≈86mA、100%>206mA 且叠加自举异常。 */
#if BOARD_DQ_VECTOR_DIAGNOSTIC
#define BOARD_DQ_CAL_POINTS 4u                                  /**< 固定四点，不随串口改变。 */
#define BOARD_DQ_CAL_POINT_US 20000u                            /**< 每点观察窗口，后10ms用于均值。 */
#define BOARD_DQ_CAL_SETTLE_US 10000u                           /**< 每点前10ms只丢弃，不参与拟合。 */
#define BOARD_DQ_CAL_DURATION_US (BOARD_DQ_CAL_POINTS*BOARD_DQ_CAL_POINT_US+5000u)
/* 5000us 余量覆盖启动等待1..3ms与点切换的一个更新周期，保证第4点完整20ms；
 * 输出中三相始终相同占空比，理想线电压为0，延长不增加稳态电流。 */
#define BOARD_DQ_CAL_DUTY_0 0u      /**< 0%，低侧常通。 */
#define BOARD_DQ_CAL_DUTY_30 540u   /**< 30%，ARR1800。 */
#define BOARD_DQ_CAL_DUTY_50 900u   /**< 50%。 */
#define BOARD_DQ_CAL_DUTY_70 1260u  /**< 70%。 */
#define BOARD_DQ_CAL_DUTIES {BOARD_DQ_CAL_DUTY_0, BOARD_DQ_CAL_DUTY_30, BOARD_DQ_CAL_DUTY_50, BOARD_DQ_CAL_DUTY_70}
#endif
/* 外设时钟/ARR/RCR/比较值只由 m1_sampling.ioc 生成，不在本头复制第二套参数。 */
#define BOARD_ENCODER_TRANSFER_LIMIT_US 40u /**< 24 bit / 1.125 MHz 约 21.34 us，40 us 为软件上限。 */
#define BOARD_ENCODER_AGE_LIMIT_US 200u     /**< 从读取开始到 ADC 完成的最大年龄，未实测。 */
#define BOARD_SAMPLE_GAP_LIMIT_US 3000u     /**< 当前配置正常1000 us；超出即判输入失步。 */
#define BOARD_BOOT_SAMPLE_LIMIT_US 10000u   /**< 测试配置首个完整有效帧最多等待 10 ms，时间由设备计数。 */
#define BOARD_TELEMETRY_PERIOD_MS 5000u     /**< 前台每5秒尝试导出一次；不影响采样或命令回执。 */
/* Keil默认2：单U50%/400ms；0/±1仅用于显式历史模式。串口不能选择。 */
#ifndef BOARD_ALIGNMENT_MODE
#if defined(MOTOR_GATE_TEST_PROFILES) || defined(MOTOR_LOCAL_PULSE_BASELINE)
#define BOARD_ALIGNMENT_MODE 0
#else
#define BOARD_ALIGNMENT_MODE 2
#endif
#endif
#if BOARD_ALIGNMENT_MODE != 0 && BOARD_ALIGNMENT_MODE != 1 && BOARD_ALIGNMENT_MODE != -1 && BOARD_ALIGNMENT_MODE != 2
#error "Alignment mode must be 0, +1, -1 or 2 (single U)"
#endif
#if BOARD_ALIGNMENT_MODE && (defined(MOTOR_GATE_TEST_PROFILES) || defined(MOTOR_LOCAL_PULSE_BASELINE))
#error "Alignment cannot use host-only legacy profiles"
#endif
#define BOARD_SINGLE_U (BOARD_ALIGNMENT_MODE == 2)
#if BOARD_DQ_CURRENT_LOOP && !BOARD_SINGLE_U
#error "DQ control requires the reviewed 20kHz single-U timer configuration"
#endif
#define BOARD_SEQUENCE_POINTS (BOARD_SINGLE_U ? 1u : (BOARD_ALIGNMENT_MODE ? 2u : 7u))
#define BOARD_SEQUENCE_LIMIT_US (BOARD_ALIGNMENT_MODE ? 420000u : 1420000u)
#ifndef BOARD_SCAN_DIRECTION
#define BOARD_SCAN_DIRECTION 1 /**< 编译期方向，反向构建显式设-1；串口不可改变。 */
#endif
#if BOARD_SCAN_DIRECTION != 1 && BOARD_SCAN_DIRECTION != -1
#error "Scan direction must be +1 or -1"
#endif
#if defined(MOTOR_GATE_TEST_PROFILES) || defined(MOTOR_LOCAL_PULSE_BASELINE)
#define BOARD_SCAN_ENABLED 0
#else
#define BOARD_SCAN_ENABLED 1
#endif
#define BOARD_SERIAL_BUFFER_BYTES 256u     /**< M3B3协议最长169B；任意16个uint32也至多237B。 */
#define BOARD_FEEDBACK_DIVIDER 10u         /**< 每10个完整有效原始帧交接一次，测试配置约100Hz，非严格周期保证。 */
#define BOARD_FEEDBACK_GAP_LIMIT_US 30000u /**< 测试配置抽帧实际中点间隔上限，不能覆盖原始流失帧。 */
#define BOARD_FEEDBACK_MAX_SPEED_RAD_S 100.0 /**< 仅估算先验：约955rpm，非实测速度保护。 */
#define BOARD_FEEDBACK_WINDOW 9u           /**< 9点窗口，正常跨8个约10ms间隔；真实dt另记。 */
#define BOARD_ADC_MAX_COUNT 4095u          /**< 12 bit ADC 原始值最大值，不代表电流已标定。 */
#define BOARD_ENCODER_MAX_COUNT 16383u     /**< 14 bit 单圈原始计数最大值。 */
/* 来自参考conf.h的标称参数，非本板实测；ADC满量程分母4096，非4095。
 * INA199A1名义50 V/V、20mΩ；无独立电流基准/母线ADC，电气正方向尚未验证。 */
#define BOARD_NOMINAL_ADC_REFERENCE_V 3.3f
#define BOARD_NOMINAL_SHUNT_OHM 0.02f
#define BOARD_NOMINAL_AMPLIFIER_GAIN 50.0f
#define BOARD_NOMINAL_A_PER_COUNT (BOARD_NOMINAL_ADC_REFERENCE_V / (4096.0f * BOARD_NOMINAL_SHUNT_OHM * BOARD_NOMINAL_AMPLIFIER_GAIN))

#endif
