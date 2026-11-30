/** 阅读定位：编译期实验边界的唯一集中入口：ARM默认REF/Q20、ADC250、一次250ms；host默认保持历史零参考以隔离回归。常量不等于硬件额定或已验证保护，变更物理边界需单独授权。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** 本批固定参数：来自板卡连接、STM32 配置和 MT6701 协议；配置值不等于实测值。
 * 输入：编译期常量；输出：board、runtime、测试共用同一约束；不持有动态状态。 */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#define BOARD_FIRMWARE_VERSION "30-20-04" /**< 2026-11-30 20:04，Asia/Shanghai；固件变更时更新。 */
#define BOARD_DQ_CCR_MIN 848u
#define BOARD_DQ_CCR_MAX 952u
#define BOARD_DQ_CCR_COUNT (BOARD_DQ_CCR_MAX - BOARD_DQ_CCR_MIN + 1u)
#define BOARD_DEVICE_TIME_HZ 1000000u       /**< 设备时间：每 tick 为 1 us。 */
#define BOARD_SAMPLING_PROFILE_ID 0x00030001u /**< 20kHz PWM、175us SSI/225us ADC、1kHz原始流；单U400ms配置。 */
/* 正式ARM默认REF +20mA q指令电流闭环；历史host夹具显式测试旧流程，新夹具用-D启用本路径。 */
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
#ifndef BOARD_REF_KP_MILLI
#define BOARD_REF_KP_MILLI 1000 /**< B对照Kp=1V/A；500可重建原基线，Ki仍150。 */
#endif
#if BOARD_REF_KP_MILLI != 500 && BOARD_REF_KP_MILLI != 1000
#error "Unsupported Kp comparison"
#endif
#define BOARD_DQ_PROFILE_ID (BOARD_DQ_VECTOR_DIAGNOSTIC ? 0x00040005u : (BOARD_REF_CURRENT_LOOP ? (BOARD_DQ_REFERENCE_MA==20 ? (BOARD_REF_KP_MILLI==1000 ? 0x00040009u : 0x00040008u) : 0x00040007u) : 0x00040001u))
#ifndef BOARD_DQ_REFERENCE_MA
#if (defined(__arm__) || defined(__ARM_ARCH)) && BOARD_REF_CURRENT_LOOP
#define BOARD_DQ_REFERENCE_MA 20
#else
#define BOARD_DQ_REFERENCE_MA 0
#endif
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC && (!BOARD_DQ_CURRENT_LOOP || BOARD_DQ_REFERENCE_MA != 0)
#error "Fixed zero-vector diagnosis requires DQ infrastructure and zero reference"
#endif
#if BOARD_REF_CURRENT_LOOP && (!BOARD_DQ_CURRENT_LOOP || BOARD_DQ_VECTOR_DIAGNOSTIC || (BOARD_DQ_REFERENCE_MA != 0 && BOARD_DQ_REFERENCE_MA != 20))
#error "REF feedback requires DQ infrastructure, no vector diagnostic and zero or +20mA reference"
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
