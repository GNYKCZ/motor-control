#include "flex_joint_ctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define Q16_ONE (65536.0)
#define Q20_ONE (1048576.0)
#define Q24_ONE (16777216.0)

static float clamp_f32(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static int32_t clamp_i32(int32_t val, int32_t lo, int32_t hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static int32_t sat_i64_to_i32(int64_t val)
{
    if (val > (int64_t)INT32_MAX) {
        return INT32_MAX;
    }
    if (val < (int64_t)INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)val;
}

static int32_t f64_to_fixed(double val, double scale)
{
    double scaled = val * scale;
    double rounded = scaled >= 0.0 ? floor(scaled + 0.5) : ceil(scaled - 0.5);
    if (rounded > (double)INT32_MAX) {
        return INT32_MAX;
    }
    if (rounded < (double)INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)rounded;
}

static inline int32_t mul_q16(int32_t a, int32_t b)
{
    int64_t prod = (int64_t)a * (int64_t)b;
    return sat_i64_to_i32((prod + (1LL << 15)) >> 16);
}

static inline int32_t mul_q20(int32_t a, int32_t b)
{
    int64_t prod = (int64_t)a * (int64_t)b;
    return sat_i64_to_i32((prod + (1LL << 19)) >> 20);
}

static inline int32_t mul_q24(int32_t a, int32_t b)
{
    int64_t prod = (int64_t)a * (int64_t)b;
    return sat_i64_to_i32((prod + (1LL << 23)) >> 24);
}

static bool config_is_valid(const flex_joint_cfg_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }
    unsigned int mode_val = (unsigned int)cfg->mode;
    if (mode_val > (unsigned int)FLEX_MODE_DUAL_OBS_AD_DOB) {
        return false;
    }
    if (!isfinite(cfg->sample_time_s) || cfg->sample_time_s <= 0.0f ||
        !isfinite(cfg->ratio) || cfg->ratio <= 0.0f ||
        !isfinite(cfg->motor_inertia) || cfg->motor_inertia <= 0.0f ||
        !isfinite(cfg->load_inertia) || cfg->load_inertia <= 0.0f ||
        !isfinite(cfg->torque_limit_Nm) || cfg->torque_limit_Nm <= 0.0f ||
        !isfinite(cfg->kp) || cfg->kp < 0.0f ||
        !isfinite(cfg->kd) || cfg->kd < 0.0f ||
        !isfinite(cfg->dob_limit_Nm) || cfg->dob_limit_Nm < 0.0f ||
        !isfinite(cfg->a_tau) || cfg->a_tau <= 0.0f || cfg->a_tau >= 1.0f ||
        !isfinite(cfg->a_dob) || cfg->a_dob <= 0.0f || cfg->a_dob >= 1.0f ||
        !isfinite(cfg->max_enc_jump_rad) || cfg->max_enc_jump_rad <= 0.0f) {
        return false;
    }
    return true;
}

void flex_joint_default_config(flex_joint_cfg_t *cfg, flex_ctrl_mode_t mode)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->mode = mode;
    cfg->sample_time_s = 0.001f;
    cfg->ratio = 8.0f;
    cfg->motor_inertia = 1.6e-5f;
    cfg->load_inertia = 3.2e-3f;
    cfg->motor_friction = 8.0e-6f;
    cfg->load_friction = 0.008f;
    cfg->torque_limit_Nm = 0.18f;
    cfg->slew_limit_Nm_per_tick = 0.0f;
    cfg->kp = 5.0f;
    cfg->kd = 0.17f;
    cfg->active_damping_baseline = 0.175f;
    cfg->active_damping_obs = 0.180f;
    cfg->dob_limit_Nm = 0.75f * 8.0f * 0.18f; /* 1.08 N·m */
    cfg->dob_inertia_scale = 1.20f;

    /* 精确离线计算冻结系数（与 flex_joint_variables.m 与 python_flex_oracle.py 对齐） */
    cfg->a_tau = 0.777767679172f;  /* exp(-2*pi*40*0.001) */
    cfg->a_dob = 0.992488530788f;  /* exp(-2*pi*1.2*0.001) */
    cfg->km_pos = 0.857209231857f; /* 14-bit DARE Motor KF alpha (q_acc=300 rad/s^2) */
    cfg->km_vel = 774.074907030f;  /* 14-bit DARE Motor KF beta [1/s] */
    cfg->kq_pos = 0.716132714221f; /* 14-bit DARE Load KF alpha (q_acc=120 rad/s^2) */
    cfg->kq_vel = 436.566682239f;  /* 14-bit DARE Load KF beta [1/s] */

    /* 6.14 Hz 预畸变 Tustin DF2T 陷波器 (zeta_z=0.08, zeta_p=0.30) */
    cfg->notch_b[0] = 0.991611835847f;
    cfg->notch_b[1] = -1.975652074607f;
    cfg->notch_b[2] = 0.985511352827f;
    cfg->notch_a[0] = 1.0f;
    cfg->notch_a[1] = -1.975652074607f;
    cfg->notch_a[2] = 0.977123188674f;

    cfg->max_enc_jump_rad = 0.15f; /* 1 ms 内输出轴超 8.6 deg 视为跳变故障 (>150 rad/s) */
    cfg->max_stale_ticks = 5u;
    cfg->use_pos_diff_motor_vel = false;
}

static void populate_q20_params(flex_joint_q20_params_t *q, const flex_joint_cfg_t *c)
{
    double ts = (double)c->sample_time_s;
    double n = (double)c->ratio;
    double jl_dob = (double)c->dob_inertia_scale * (double)c->load_inertia;

    q->inv_ratio_q24 = f64_to_fixed(1.0 / n, Q24_ONE);
    q->inv_ts_q16 = f64_to_fixed(1.0 / ts, Q16_ONE);
    q->ts_q24 = f64_to_fixed(ts, Q24_ONE);
    q->torque_limit_q20 = f64_to_fixed((double)c->torque_limit_Nm, Q20_ONE);
    q->slew_limit_q20 = c->slew_limit_Nm_per_tick > 0.0f
        ? f64_to_fixed((double)c->slew_limit_Nm_per_tick, Q20_ONE)
        : 0;
    q->kp_q16 = f64_to_fixed((double)c->kp, Q16_ONE);
    q->kd_q20 = f64_to_fixed((double)c->kd, Q20_ONE);
    q->ad_base_q20 = f64_to_fixed((double)c->active_damping_baseline, Q20_ONE);
    q->ad_obs_q20 = f64_to_fixed((double)c->active_damping_obs, Q20_ONE);
    q->dob_limit_q20 = f64_to_fixed((double)c->dob_limit_Nm, Q20_ONE);
    q->a_tau_q24 = f64_to_fixed((double)c->a_tau, Q24_ONE);
    q->one_minus_a_tau_q24 = f64_to_fixed(1.0 - (double)c->a_tau, Q24_ONE);
    q->a_dob_q24 = f64_to_fixed((double)c->a_dob, Q24_ONE);
    q->one_minus_a_dob_q24 = f64_to_fixed(1.0 - (double)c->a_dob, Q24_ONE);
    q->km_pos_q24 = f64_to_fixed((double)c->km_pos, Q24_ONE);
    q->km_vel_q16 = f64_to_fixed((double)c->km_vel, Q16_ONE);
    q->kq_pos_q24 = f64_to_fixed((double)c->kq_pos, Q24_ONE);
    q->kq_vel_q16 = f64_to_fixed((double)c->kq_vel, Q16_ONE);
    q->half_ratio_q20 = f64_to_fixed(0.5 * n, Q20_ONE);
    q->n_fm_q24 = f64_to_fixed(n * (double)c->motor_friction, Q24_ONE);
    q->fl_q24 = f64_to_fixed((double)c->load_friction, Q24_ONE);
    q->n_jm_over_ts_q24 = f64_to_fixed((n * (double)c->motor_inertia) / ts, Q24_ONE);
    q->jl_dob_over_ts_q24 = f64_to_fixed(jl_dob / ts, Q24_ONE);
    for (int i = 0; i < 3; ++i) {
        q->notch_b_q24[i] = f64_to_fixed((double)c->notch_b[i], Q24_ONE);
        q->notch_a_q24[i] = f64_to_fixed((double)c->notch_a[i], Q24_ONE);
    }
    q->max_enc_jump_q20 = f64_to_fixed((double)c->max_enc_jump_rad, Q20_ONE);
}

void flex_joint_reset_states(flex_joint_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->initialized = false;
    ctx->last_seq = 0u;
    ctx->stale_count = 0u;
    ctx->u_acting = 0.0f;
    ctx->u_pending = 0.0f;
    ctx->thm_hat = 0.0f;
    ctx->omm_hat = 0.0f;
    ctx->q_hat = 0.0f;
    ctx->qd_hat = 0.0f;
    ctx->taum_hat = 0.0f;
    ctx->r_dob = 0.0f;
    ctx->q_prev = 0.0f;
    ctx->tm_prev = 0.0f;
    ctx->nz1 = 0.0f;
    ctx->nz2 = 0.0f;

    ctx->u_acting_q20 = 0;
    ctx->u_pending_q20 = 0;
    ctx->thm_hat_q20 = 0;
    ctx->omm_hat_q20 = 0;
    ctx->q_hat_q20 = 0;
    ctx->qd_hat_q20 = 0;
    ctx->taum_hat_q20 = 0;
    ctx->r_dob_q20 = 0;
    ctx->q_prev_q20 = 0;
    ctx->tm_prev_q20 = 0;
    ctx->nz1_q20 = 0;
    ctx->nz2_q20 = 0;
}

bool flex_joint_init(flex_joint_ctx_t *ctx, const flex_joint_cfg_t *cfg)
{
    if (ctx == NULL) {
        return false;
    }
    memset(ctx, 0, sizeof(*ctx));
    if (!config_is_valid(cfg)) {
        ctx->state = FLEX_STATE_FAULT;
        ctx->fault_mask = FLEX_FAULT_INVALID_CFG;
        return false;
    }
    ctx->cfg = *cfg;
    populate_q20_params(&ctx->q20, &ctx->cfg);
    flex_joint_reset_states(ctx);
    ctx->state = FLEX_STATE_READY;
    ctx->fault_mask = FLEX_FAULT_NONE;
    return true;
}

bool flex_joint_arm(flex_joint_ctx_t *ctx)
{
    if (ctx == NULL || ctx->state != FLEX_STATE_READY || ctx->fault_mask != FLEX_FAULT_NONE) {
        return false;
    }
    flex_joint_reset_states(ctx);
    ctx->state = FLEX_STATE_RUN;
    return true;
}

void flex_joint_disarm(flex_joint_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    flex_joint_reset_states(ctx);
    if (ctx->state != FLEX_STATE_FAULT) {
        ctx->state = FLEX_STATE_READY;
    }
}

bool flex_joint_clear_fault(flex_joint_ctx_t *ctx)
{
    if (ctx == NULL) {
        return false;
    }
    if ((ctx->fault_mask & FLEX_FAULT_INVALID_CFG) != 0u) {
        return false;
    }
    ctx->fault_mask = FLEX_FAULT_NONE;
    flex_joint_reset_states(ctx);
    ctx->state = FLEX_STATE_READY;
    return true;
}

static bool validate_input_and_latch(flex_joint_ctx_t *ctx, const flex_joint_input_t *in,
                                     flex_joint_output_t *fail_out)
{
    memset(fail_out, 0, sizeof(*fail_out));
    if (ctx == NULL || in == NULL) {
        fail_out->state = FLEX_STATE_FAULT;
        fail_out->fault_mask = FLEX_FAULT_NON_FINITE;
        return false;
    }
    if (ctx->state == FLEX_STATE_FAULT) {
        fail_out->state = FLEX_STATE_FAULT;
        fail_out->fault_mask = ctx->fault_mask;
        return false;
    }
    if (ctx->state != FLEX_STATE_RUN) {
        fail_out->state = ctx->state;
        fail_out->fault_mask = FLEX_FAULT_NOT_ARMED;
        return false;
    }
    if (!isfinite(in->ref_rad) || !isfinite(in->ref_vel_rad_s) ||
        !isfinite(in->theta_m_rad) || !isfinite(in->omega_m_ideal_rad_s) ||
        !isfinite(in->q_rad)) {
        ctx->fault_mask |= FLEX_FAULT_NON_FINITE;
        ctx->state = FLEX_STATE_FAULT;
        fail_out->state = FLEX_STATE_FAULT;
        fail_out->fault_mask = ctx->fault_mask;
        return false;
    }
    if (in->check_seq && ctx->cfg.max_stale_ticks > 0u && ctx->initialized) {
        if (in->seq == ctx->last_seq) {
            ctx->stale_count++;
            if (ctx->stale_count >= ctx->cfg.max_stale_ticks) {
                ctx->fault_mask |= FLEX_FAULT_ENC_STALE;
                ctx->state = FLEX_STATE_FAULT;
                fail_out->state = FLEX_STATE_FAULT;
                fail_out->fault_mask = ctx->fault_mask;
                return false;
            }
        } else {
            ctx->stale_count = 0u;
        }
    }
    ctx->last_seq = in->seq;
    return true;
}

flex_joint_output_t flex_joint_step_f32(flex_joint_ctx_t *ctx, const flex_joint_input_t *in)
{
    flex_joint_output_t out;
    if (!validate_input_and_latch(ctx, in, &out)) {
        return out;
    }

    const flex_joint_cfg_t *c = &ctx->cfg;
    const float ts = c->sample_time_s;
    const float inv_ts = 1.0f / ts;
    const float n = c->ratio;
    const float inv_n = 1.0f / n;
    const float jl_dob = c->dob_inertia_scale * c->load_inertia;
    const float ym = in->theta_m_rad;
    const float yq = in->q_rad;

    float om_meas = 0.0f;
    float qd_diff = 0.0f;

    if (!ctx->initialized) {
        ctx->thm_hat = ym;
        ctx->omm_hat = 0.0f;
        ctx->q_hat = yq;
        ctx->qd_hat = 0.0f;
        ctx->taum_hat = 0.0f;
        ctx->r_dob = 0.0f;
        ctx->q_prev = yq;
        ctx->tm_prev = ym;
        ctx->nz1 = 0.0f;
        ctx->nz2 = 0.0f;
        om_meas = c->use_pos_diff_motor_vel ? 0.0f : (in->omega_m_ideal_rad_s * inv_n);
        qd_diff = 0.0f;
        ctx->initialized = true;
    } else {
        float dq = yq - ctx->q_prev;
        float dtm_out = (ym - ctx->tm_prev) * inv_n;
        if (fabsf(dq) > c->max_enc_jump_rad || fabsf(dtm_out) > c->max_enc_jump_rad) {
            ctx->fault_mask |= FLEX_FAULT_ENC_JUMP;
            ctx->state = FLEX_STATE_FAULT;
            out.state = FLEX_STATE_FAULT;
            out.fault_mask = ctx->fault_mask;
            return out;
        }

        float p_prev = n * c->motor_inertia * ctx->omm_hat + jl_dob * ctx->qd_hat;
        float taum_prev = ctx->taum_hat;
        ctx->taum_hat = c->a_tau * ctx->taum_hat + (1.0f - c->a_tau) * ctx->u_acting;

        float thm_p = ctx->thm_hat + ts * ctx->omm_hat;
        float im = ym - thm_p;
        ctx->thm_hat = thm_p + c->km_pos * im;
        ctx->omm_hat = ctx->omm_hat + c->km_vel * im;

        float q_p = ctx->q_hat + ts * ctx->qd_hat;
        float iq = yq - q_p;
        ctx->q_hat = q_p + c->kq_pos * iq;
        ctx->qd_hat = ctx->qd_hat + c->kq_vel * iq;

        float p_curr = n * c->motor_inertia * ctx->omm_hat + jl_dob * ctx->qd_hat;
        float d_raw = n * 0.5f * (taum_prev + ctx->taum_hat)
                    - n * c->motor_friction * ctx->omm_hat
                    - c->load_friction * ctx->qd_hat
                    - (p_curr - p_prev) * inv_ts;
        ctx->r_dob = c->a_dob * ctx->r_dob + (1.0f - c->a_dob) * d_raw;

        om_meas = c->use_pos_diff_motor_vel ? (dtm_out * inv_ts) : (in->omega_m_ideal_rad_s * inv_n);
        qd_diff = dq * inv_ts;
    }

    ctx->q_prev = yq;
    ctx->tm_prev = ym;

    float u_req = 0.0f;
    float qd_out = qd_diff;
    switch (c->mode) {
    case FLEX_MODE_MOTOR_PD:
        u_req = (c->kp * (in->ref_rad - ym * inv_n) - c->kd * om_meas) * inv_n;
        qd_out = om_meas;
        break;
    case FLEX_MODE_DUAL_PD:
        u_req = (c->kp * (in->ref_rad - yq) - c->kd * om_meas) * inv_n;
        break;
    case FLEX_MODE_DUAL_AD:
        u_req = (c->kp * (in->ref_rad - yq) - c->kd * om_meas
                 - c->active_damping_baseline * qd_diff) * inv_n;
        break;
    case FLEX_MODE_DUAL_NOTCH: {
        float ep = in->ref_rad - yq;
        float ep_f = c->notch_b[0] * ep + ctx->nz1;
        ctx->nz1 = c->notch_b[1] * ep - c->notch_a[1] * ep_f + ctx->nz2;
        ctx->nz2 = c->notch_b[2] * ep - c->notch_a[2] * ep_f;
        u_req = (c->kp * ep_f - c->kd * om_meas) * inv_n;
        break;
    }
    case FLEX_MODE_DUAL_OBS_AD_DOB:
    default: {
        float d_comp = clamp_f32(ctx->r_dob, -c->dob_limit_Nm, c->dob_limit_Nm);
        u_req = (c->kp * (in->ref_rad - ctx->q_hat)
                 - c->kd * (ctx->omm_hat * inv_n - in->ref_vel_rad_s)
                 - c->active_damping_obs * (ctx->qd_hat - in->ref_vel_rad_s)
                 + d_comp) * inv_n;
        qd_out = ctx->qd_hat;
        break;
    }
    }

    float u_limited = u_req;
    if (c->slew_limit_Nm_per_tick > 0.0f) {
        u_limited = clamp_f32(u_limited,
                              ctx->u_pending - c->slew_limit_Nm_per_tick,
                              ctx->u_pending + c->slew_limit_Nm_per_tick);
    }
    float u_sat = clamp_f32(u_limited, -c->torque_limit_Nm, c->torque_limit_Nm);
    bool sat = (u_sat != u_req);

    /* 严格更新因果延迟槽：下拍执行 u_pending，再下拍执行 u_sat */
    ctx->u_acting = ctx->u_pending;
    ctx->u_pending = u_sat;

    out.u_cmd_Nm = u_sat;
    out.q_dot_est_rad_s = qd_out;
    out.tau_d_est_Nm = ctx->r_dob;
    out.fault_mask = ctx->fault_mask;
    out.state = ctx->state;
    out.saturated = sat;
    return out;
}

int32_t flex_joint_step_q20_raw(flex_joint_ctx_t *ctx,
                                int32_t ref_q20,
                                int32_t ref_vel_q20,
                                int32_t ym_q20,
                                int32_t om_ideal_q20,
                                int32_t yq_q20,
                                int32_t *qd_est_q20_out,
                                int32_t *dob_est_q20_out)
{
    const flex_joint_q20_params_t *qp = &ctx->q20;
    const flex_ctrl_mode_t mode = ctx->cfg.mode;
    int32_t om_meas_q20 = 0;
    int32_t qd_diff_q20 = 0;

    if (!ctx->initialized) {
        ctx->thm_hat_q20 = ym_q20;
        ctx->omm_hat_q20 = 0;
        ctx->q_hat_q20 = yq_q20;
        ctx->qd_hat_q20 = 0;
        ctx->taum_hat_q20 = 0;
        ctx->r_dob_q20 = 0;
        ctx->q_prev_q20 = yq_q20;
        ctx->tm_prev_q20 = ym_q20;
        ctx->nz1_q20 = 0;
        ctx->nz2_q20 = 0;
        om_meas_q20 = ctx->cfg.use_pos_diff_motor_vel ? 0 : mul_q24(om_ideal_q20, qp->inv_ratio_q24);
        qd_diff_q20 = 0;
        ctx->initialized = true;
    } else {
        int64_t dq64 = (int64_t)yq_q20 - (int64_t)ctx->q_prev_q20;
        int32_t dq_q20 = sat_i64_to_i32(dq64);
        int32_t dtm_out_q20 = mul_q24(sat_i64_to_i32((int64_t)ym_q20 - (int64_t)ctx->tm_prev_q20), qp->inv_ratio_q24);
        int64_t abs_dq = dq64 < 0 ? -dq64 : dq64;
        int64_t abs_dtm = dtm_out_q20 < 0 ? -(int64_t)dtm_out_q20 : (int64_t)dtm_out_q20;
        if (abs_dq > (int64_t)qp->max_enc_jump_q20 || abs_dtm > (int64_t)qp->max_enc_jump_q20) {
            ctx->fault_mask |= FLEX_FAULT_ENC_JUMP;
            ctx->state = FLEX_STATE_FAULT;
            if (qd_est_q20_out != NULL) { *qd_est_q20_out = 0; }
            if (dob_est_q20_out != NULL) { *dob_est_q20_out = 0; }
            return 0;
        }

        int32_t p_prev_over_ts_q20 = mul_q24(ctx->omm_hat_q20, qp->n_jm_over_ts_q24)
                                   + mul_q24(ctx->qd_hat_q20, qp->jl_dob_over_ts_q24);
        int32_t taum_prev_q20 = ctx->taum_hat_q20;
        ctx->taum_hat_q20 = mul_q24(ctx->taum_hat_q20, qp->a_tau_q24)
                          + mul_q24(ctx->u_acting_q20, qp->one_minus_a_tau_q24);

        int32_t thm_p_q20 = ctx->thm_hat_q20 + mul_q24(ctx->omm_hat_q20, qp->ts_q24);
        int32_t im_q20 = ym_q20 - thm_p_q20;
        ctx->thm_hat_q20 = thm_p_q20 + mul_q24(im_q20, qp->km_pos_q24);
        ctx->omm_hat_q20 = ctx->omm_hat_q20 + mul_q16(im_q20, qp->km_vel_q16);

        int32_t q_p_q20 = ctx->q_hat_q20 + mul_q24(ctx->qd_hat_q20, qp->ts_q24);
        int32_t iq_q20 = yq_q20 - q_p_q20;
        ctx->q_hat_q20 = q_p_q20 + mul_q24(iq_q20, qp->kq_pos_q24);
        ctx->qd_hat_q20 = ctx->qd_hat_q20 + mul_q16(iq_q20, qp->kq_vel_q16);

        int32_t p_curr_over_ts_q20 = mul_q24(ctx->omm_hat_q20, qp->n_jm_over_ts_q24)
                                   + mul_q24(ctx->qd_hat_q20, qp->jl_dob_over_ts_q24);
        int32_t taum_sum_q20 = taum_prev_q20 + ctx->taum_hat_q20;
        int32_t d_raw_q20 = mul_q20(taum_sum_q20, qp->half_ratio_q20)
                          - mul_q24(ctx->omm_hat_q20, qp->n_fm_q24)
                          - mul_q24(ctx->qd_hat_q20, qp->fl_q24)
                          - (p_curr_over_ts_q20 - p_prev_over_ts_q20);
        ctx->r_dob_q20 = mul_q24(ctx->r_dob_q20, qp->a_dob_q24)
                       + mul_q24(d_raw_q20, qp->one_minus_a_dob_q24);

        om_meas_q20 = ctx->cfg.use_pos_diff_motor_vel
            ? mul_q16(dtm_out_q20, qp->inv_ts_q16)
            : mul_q24(om_ideal_q20, qp->inv_ratio_q24);
        qd_diff_q20 = mul_q16(dq_q20, qp->inv_ts_q16);
    }

    ctx->q_prev_q20 = yq_q20;
    ctx->tm_prev_q20 = ym_q20;

    int32_t tau_out_q20 = 0;
    int32_t qd_out_q20 = qd_diff_q20;
    switch (mode) {
    case FLEX_MODE_MOTOR_PD: {
        int32_t thm_out = mul_q24(ym_q20, qp->inv_ratio_q24);
        tau_out_q20 = mul_q16(ref_q20 - thm_out, qp->kp_q16)
                    - mul_q20(om_meas_q20, qp->kd_q20);
        qd_out_q20 = om_meas_q20;
        break;
    }
    case FLEX_MODE_DUAL_PD:
        tau_out_q20 = mul_q16(ref_q20 - yq_q20, qp->kp_q16)
                    - mul_q20(om_meas_q20, qp->kd_q20);
        break;
    case FLEX_MODE_DUAL_AD:
        tau_out_q20 = mul_q16(ref_q20 - yq_q20, qp->kp_q16)
                    - mul_q20(om_meas_q20, qp->kd_q20)
                    - mul_q20(qd_diff_q20, qp->ad_base_q20);
        break;
    case FLEX_MODE_DUAL_NOTCH: {
        int32_t ep = ref_q20 - yq_q20;
        int32_t ep_f = mul_q24(ep, qp->notch_b_q24[0]) + ctx->nz1_q20;
        ctx->nz1_q20 = mul_q24(ep, qp->notch_b_q24[1])
                     - mul_q24(ep_f, qp->notch_a_q24[1]) + ctx->nz2_q20;
        ctx->nz2_q20 = mul_q24(ep, qp->notch_b_q24[2])
                     - mul_q24(ep_f, qp->notch_a_q24[2]);
        tau_out_q20 = mul_q16(ep_f, qp->kp_q16)
                    - mul_q20(om_meas_q20, qp->kd_q20);
        break;
    }
    case FLEX_MODE_DUAL_OBS_AD_DOB:
    default: {
        int32_t d_comp_q20 = clamp_i32(ctx->r_dob_q20, -qp->dob_limit_q20, qp->dob_limit_q20);
        int32_t om_out_q20 = mul_q24(ctx->omm_hat_q20, qp->inv_ratio_q24);
        tau_out_q20 = mul_q16(ref_q20 - ctx->q_hat_q20, qp->kp_q16)
                    - mul_q20(om_out_q20 - ref_vel_q20, qp->kd_q20)
                    - mul_q20(ctx->qd_hat_q20 - ref_vel_q20, qp->ad_obs_q20)
                    + d_comp_q20;
        qd_out_q20 = ctx->qd_hat_q20;
        break;
    }
    }

    int32_t u_req_q20 = mul_q24(tau_out_q20, qp->inv_ratio_q24);
    int32_t u_lim_q20 = u_req_q20;
    if (qp->slew_limit_q20 > 0) {
        u_lim_q20 = clamp_i32(u_lim_q20,
                              ctx->u_pending_q20 - qp->slew_limit_q20,
                              ctx->u_pending_q20 + qp->slew_limit_q20);
    }
    int32_t u_sat_q20 = clamp_i32(u_lim_q20, -qp->torque_limit_q20, qp->torque_limit_q20);

    ctx->u_acting_q20 = ctx->u_pending_q20;
    ctx->u_pending_q20 = u_sat_q20;

    if (qd_est_q20_out != NULL) { *qd_est_q20_out = qd_out_q20; }
    if (dob_est_q20_out != NULL) { *dob_est_q20_out = ctx->r_dob_q20; }
    return u_sat_q20;
}

flex_joint_output_t flex_joint_step_q20(flex_joint_ctx_t *ctx, const flex_joint_input_t *in)
{
    flex_joint_output_t out;
    if (!validate_input_and_latch(ctx, in, &out)) {
        return out;
    }

    int32_t qd_q20 = 0;
    int32_t dob_q20 = 0;
    int32_t u_q20 = flex_joint_step_q20_raw(
        ctx,
        f64_to_fixed((double)in->ref_rad, Q20_ONE),
        f64_to_fixed((double)in->ref_vel_rad_s, Q20_ONE),
        f64_to_fixed((double)in->theta_m_rad, Q20_ONE),
        f64_to_fixed((double)in->omega_m_ideal_rad_s, Q20_ONE),
        f64_to_fixed((double)in->q_rad, Q20_ONE),
        &qd_q20, &dob_q20);

    out.u_cmd_Nm = (float)((double)u_q20 / Q20_ONE);
    out.q_dot_est_rad_s = (float)((double)qd_q20 / Q20_ONE);
    out.tau_d_est_Nm = (float)((double)dob_q20 / Q20_ONE);
    out.fault_mask = ctx->fault_mask;
    out.state = ctx->state;
    out.saturated = (u_q20 >= ctx->q20.torque_limit_q20 || u_q20 <= -ctx->q20.torque_limit_q20);
    return out;
}

static int sil_eval_common(int mode, int n_ticks, bool use_q20,
                           const double *ref_rad, const double *ref_vel,
                           const double *ym_rad, const double *om_rad_s, const double *yq_rad,
                           double *out_cmd_Nm, double *out_dob_Nm)
{
    if (n_ticks <= 0 || ref_rad == NULL || ref_vel == NULL || ym_rad == NULL ||
        om_rad_s == NULL || yq_rad == NULL || out_cmd_Nm == NULL || out_dob_Nm == NULL) {
        return -1;
    }
    flex_joint_cfg_t cfg;
    flex_joint_ctx_t ctx;
    flex_joint_default_config(&cfg, (flex_ctrl_mode_t)mode);
    if (!flex_joint_init(&ctx, &cfg) || !flex_joint_arm(&ctx)) {
        return -2;
    }
    for (int k = 0; k < n_ticks; ++k) {
        flex_joint_input_t in;
        in.ref_rad = (float)ref_rad[k];
        in.ref_vel_rad_s = (float)ref_vel[k];
        in.theta_m_rad = (float)ym_rad[k];
        in.omega_m_ideal_rad_s = (float)om_rad_s[k];
        in.q_rad = (float)yq_rad[k];
        in.seq = (uint32_t)k;
        in.check_seq = true;
        flex_joint_output_t o = use_q20 ? flex_joint_step_q20(&ctx, &in) : flex_joint_step_f32(&ctx, &in);
        if (o.state != FLEX_STATE_RUN || o.fault_mask != FLEX_FAULT_NONE) {
            return -3;
        }
        out_cmd_Nm[k] = (double)o.u_cmd_Nm;
        out_dob_Nm[k] = (double)o.tau_d_est_Nm;
    }
    return 0;
}

int flex_joint_sil_eval_f32(int mode, int n_ticks,
                            const double *ref_rad, const double *ref_vel,
                            const double *ym_rad, const double *om_rad_s, const double *yq_rad,
                            double *out_cmd_Nm, double *out_dob_Nm)
{
    return sil_eval_common(mode, n_ticks, false, ref_rad, ref_vel, ym_rad, om_rad_s, yq_rad,
                           out_cmd_Nm, out_dob_Nm);
}

int flex_joint_sil_eval_q20(int mode, int n_ticks,
                            const double *ref_rad, const double *ref_vel,
                            const double *ym_rad, const double *om_rad_s, const double *yq_rad,
                            double *out_cmd_Nm, double *out_dob_Nm)
{
    return sil_eval_common(mode, n_ticks, true, ref_rad, ref_vel, ym_rad, om_rad_s, yq_rad,
                           out_cmd_Nm, out_dob_Nm);
}
