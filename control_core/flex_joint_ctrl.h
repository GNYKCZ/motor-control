#ifndef FLEX_JOINT_CTRL_H
#define FLEX_JOINT_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 硬件无关双编码器柔性关节离散控制核（纯 C99，零动态分配，零 HAL/寄存器依赖）。
 *
 * 物理单位与方向约定（与 Issue #2 及 simulation/flex_joint/flex_joint_parameters.m 一致）：
 *   - 角度：rad；角速度：rad/s；控制周期 Ts = 0.001 s (1 kHz)
 *   - 电机侧与输出侧满足理想减速比 N = 8（theta_m / N 对应输出端等效电机角）
 *   - 控制输出 u_cmd_Nm 为电机侧力矩指令，硬限幅 ±0.18 N·m（输出侧等效 ±1.44 N·m）
 *   - 广义动量观测器输出 tau_d_est_Nm 为输出侧反向外部扰动与摩擦估计值 [N·m]
 *   - 因果流水线：外部存在一拍控制延迟（Unit Delay），故内部保存两槽移位寄存器：
 *       u_acting  = 刚结束区间 [k-1, k) 实际驱动对象的饱和力矩指令
 *       u_pending = 上一拍算完、将在当前区间 [k, k+1) 驱动对象的饱和力矩指令
 */

typedef enum {
    FLEX_MODE_MOTOR_PD = 0,       /* 基线 A：单电机编码器 PD */
    FLEX_MODE_DUAL_PD = 1,        /* 基线 B：双编码器 PD（外环输出角 + 电机速度） */
    FLEX_MODE_DUAL_AD = 2,        /* 基线 C：双编码器 + 后向差分主动阻尼 (B=0.175) */
    FLEX_MODE_DUAL_NOTCH = 3,     /* 对照 D：双编码器 + 外环预畸变 Tustin DF2T 陷波器 */
    FLEX_MODE_DUAL_OBS_AD_DOB = 4 /* 升级主方案：稳态卡尔曼速度观测器 + 速度前馈主动阻尼 + GMDOB */
} flex_ctrl_mode_t;

typedef enum {
    FLEX_STATE_IDLE = 0,
    FLEX_STATE_READY = 1,
    FLEX_STATE_RUN = 2,
    FLEX_STATE_FAULT = 3
} flex_ctrl_state_t;

typedef enum {
    FLEX_FAULT_NONE = 0u,
    FLEX_FAULT_NON_FINITE = (1u << 0),    /* 输入或参考含 NaN / ±Inf（限幅前拦截） */
    FLEX_FAULT_ENC_JUMP = (1u << 1),      /* 单拍编码器角度跳变超过物理上限 */
    FLEX_FAULT_ENC_STALE = (1u << 2),     /* 编码器帧序号连续重复超时（断连/冻结） */
    FLEX_FAULT_NOT_ARMED = (1u << 3),     /* 未进入 RUN 态尝试输出 */
    FLEX_FAULT_INVALID_CFG = (1u << 4)    /* 参数配置非法 */
} flex_fault_bits_t;

typedef struct {
    flex_ctrl_mode_t mode;
    float sample_time_s;
    float ratio;
    float motor_inertia;
    float load_inertia;
    float motor_friction;
    float load_friction;
    float torque_limit_Nm;
    float slew_limit_Nm_per_tick; /* <= 0 表示关闭斜率限幅 */
    float kp;
    float kd;
    float active_damping_baseline;
    float active_damping_obs;
    float dob_limit_Nm;
    float dob_inertia_scale;
    float a_tau;
    float a_dob;
    float km_pos;
    float km_vel;
    float kq_pos;
    float kq_vel;
    float notch_b[3];
    float notch_a[3];             /* notch_a[0] == 1.0f */
    float max_enc_jump_rad;       /* 单拍输出侧最大允许角位移，默认 0.15 rad */
    uint32_t max_stale_ticks;     /* 允许最大连续重复帧序号拍数，0 关闭检查 */
    bool use_pos_diff_motor_vel;  /* true: 基线模式用电机角后向差分估速 */
} flex_joint_cfg_t;

/* Q20 定点预计算参数表（全部在初始化阶段一次性换算，运行热路径零浮点/零除法） */
typedef struct {
    int32_t inv_ratio_q24;
    int32_t inv_ts_q16;
    int32_t ts_q24;
    int32_t torque_limit_q20;
    int32_t slew_limit_q20;
    int32_t kp_q16;
    int32_t kd_q20;
    int32_t ad_base_q20;
    int32_t ad_obs_q20;
    int32_t dob_limit_q20;
    int32_t a_tau_q24;
    int32_t one_minus_a_tau_q24;
    int32_t a_dob_q24;
    int32_t one_minus_a_dob_q24;
    int32_t km_pos_q24;
    int32_t km_vel_q16;
    int32_t kq_pos_q24;
    int32_t kq_vel_q16;
    int32_t half_ratio_q20;
    int32_t n_fm_q24;
    int32_t fl_q24;
    int32_t n_jm_over_ts_q24;
    int32_t jl_dob_over_ts_q24;
    int32_t notch_b_q24[3];
    int32_t notch_a_q24[3];
    int32_t max_enc_jump_q20;
} flex_joint_q20_params_t;

typedef struct {
    float ref_rad;
    float ref_vel_rad_s;
    float theta_m_rad;
    float omega_m_ideal_rad_s; /* 仅用于复现理想 S2 基线；非理想/硬件路径传 0 */
    float q_rad;
    uint32_t seq;              /* 单调帧序号，用于 stale 监测 */
    bool check_seq;
} flex_joint_input_t;

typedef struct {
    float u_cmd_Nm;
    float q_dot_est_rad_s;
    float tau_d_est_Nm;
    uint32_t fault_mask;
    flex_ctrl_state_t state;
    bool saturated;
} flex_joint_output_t;

typedef struct {
    flex_joint_cfg_t cfg;
    flex_joint_q20_params_t q20;
    flex_ctrl_state_t state;
    uint32_t fault_mask;
    uint32_t last_seq;
    uint32_t stale_count;
    bool initialized;

    /* IEEE-754 单精度控制状态 */
    float u_acting;
    float u_pending;
    float thm_hat;
    float omm_hat;
    float q_hat;
    float qd_hat;
    float taum_hat;
    float r_dob;
    float q_prev;
    float tm_prev;
    float nz1;
    float nz2;

    /* Q20 定点控制状态（全部信号按 1<<20 标度，范围 ±2048，分辨率 ~9.5e-7） */
    int32_t u_acting_q20;
    int32_t u_pending_q20;
    int32_t thm_hat_q20;
    int32_t omm_hat_q20;
    int32_t q_hat_q20;
    int32_t qd_hat_q20;
    int32_t taum_hat_q20;
    int32_t r_dob_q20;
    int32_t q_prev_q20;
    int32_t tm_prev_q20;
    int32_t nz1_q20;
    int32_t nz2_q20;
} flex_joint_ctx_t;

/* 填充冻结的名义参数表（与 simulation/flex_joint/flex_joint_parameters.m 完全一致）。 */
void flex_joint_default_config(flex_joint_cfg_t *cfg, flex_ctrl_mode_t mode);

/* 校验参数并初始化上下文，重置所有内部状态并进入 READY 态。非法参数返回 false 并锁存 FAULT。 */
bool flex_joint_init(flex_joint_ctx_t *ctx, const flex_joint_cfg_t *cfg);

/* 状态迁移控制：从 READY 切入 RUN；FAULT 态下必须先调用 flex_joint_clear_fault 才能重新使能。 */
bool flex_joint_arm(flex_joint_ctx_t *ctx);
void flex_joint_disarm(flex_joint_ctx_t *ctx);
bool flex_joint_clear_fault(flex_joint_ctx_t *ctx);
void flex_joint_reset_states(flex_joint_ctx_t *ctx);

/* 单拍执行入口：IEEE-754 单精度浮点后端。 */
flex_joint_output_t flex_joint_step_f32(flex_joint_ctx_t *ctx, const flex_joint_input_t *in);

/* 单拍执行入口：纯整数 Q20 定点后端（热路径零浮点运算、零除法，专为无 FPU Cortex-M3 优化）。 */
flex_joint_output_t flex_joint_step_q20(flex_joint_ctx_t *ctx, const flex_joint_input_t *in);

/* 纯整数定点快速单拍内核（无 float 转换，供 STM32 DWT 周期剖析与定点 PIL 直接调用）。 */
int32_t flex_joint_step_q20_raw(flex_joint_ctx_t *ctx,
                                int32_t ref_q20,
                                int32_t ref_vel_q20,
                                int32_t ym_q20,
                                int32_t om_ideal_q20,
                                int32_t yq_q20,
                                int32_t *qd_est_q20_out,
                                int32_t *dob_est_q20_out);

/* 主机 SIL 批量对比导出接口（供 Python ctypes / CTest 交叉验算）。 */
int flex_joint_sil_eval_f32(int mode, int n_ticks,
                            const double *ref_rad, const double *ref_vel,
                            const double *ym_rad, const double *om_rad_s, const double *yq_rad,
                            double *out_cmd_Nm, double *out_dob_Nm);

int flex_joint_sil_eval_q20(int mode, int n_ticks,
                            const double *ref_rad, const double *ref_vel,
                            const double *ym_rad, const double *om_rad_s, const double *yq_rad,
                            double *out_cmd_Nm, double *out_dob_Nm);

#ifdef __cplusplus
}
#endif

#endif /* FLEX_JOINT_CTRL_H */
