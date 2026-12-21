#include "flex_joint_ctrl.h"
#include "flex_pil_protocol.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRatio = 8.0;
constexpr double kJm = 1.6e-5;
constexpr double kJlNom = 3.2e-3;
constexpr double kKsNom = 6.0;
constexpr double kDsNom = 0.006;
constexpr double kFm = 8.0e-6;
constexpr double kFl = 0.008;
constexpr double kWTau = 2.0 * kPi * 40.0;
constexpr double kTs = 0.001;
constexpr double kDtRk4 = 0.00025;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

struct PlantParams {
    double jl = kJlNom;
    double ks = kKsNom;
    double ds = kDsNom;
    double coulomb_load = 0.0;
};

using Vec5 = std::array<double, 5>;

Vec5 plant_rhs(const Vec5 &x, double u_cmd, double load_t, const PlantParams &pp)
{
    double fl_c = pp.coulomb_load > 0.0 ? pp.coulomb_load * std::tanh(x[3] / 0.02) : 0.0;
    Vec5 dx{};
    dx[0] = x[1];
    dx[1] = (-pp.ks / (kRatio * kRatio * kJm)) * x[0]
          - ((kFm + pp.ds / (kRatio * kRatio)) / kJm) * x[1]
          + (pp.ks / (kRatio * kJm)) * x[2]
          + (pp.ds / (kRatio * kJm)) * x[3]
          + (1.0 / kJm) * x[4];
    dx[2] = x[3];
    dx[3] = (pp.ks / (kRatio * pp.jl)) * x[0]
          + (pp.ds / (kRatio * pp.jl)) * x[1]
          - (pp.ks / pp.jl) * x[2]
          - ((kFl + pp.ds) / pp.jl) * x[3]
          - (1.0 / pp.jl) * (load_t + fl_c);
    dx[4] = kWTau * (u_cmd - x[4]);
    return dx;
}

void rk4_step_1ms(Vec5 &x, double u_cmd, double load_t, const PlantParams &pp)
{
    for (int sub = 0; sub < 4; ++sub) {
        Vec5 k1 = plant_rhs(x, u_cmd, load_t, pp);
        Vec5 x2{}, x3{}, x4{};
        for (int i = 0; i < 5; ++i) { x2[i] = x[i] + 0.5 * kDtRk4 * k1[i]; }
        Vec5 k2 = plant_rhs(x2, u_cmd, load_t, pp);
        for (int i = 0; i < 5; ++i) { x3[i] = x[i] + 0.5 * kDtRk4 * k2[i]; }
        Vec5 k3 = plant_rhs(x3, u_cmd, load_t, pp);
        for (int i = 0; i < 5; ++i) { x4[i] = x[i] + kDtRk4 * k3[i]; }
        Vec5 k4 = plant_rhs(x4, u_cmd, load_t, pp);
        for (int i = 0; i < 5; ++i) {
            x[i] += (kDtRk4 / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
    }
}

struct SimResult {
    std::vector<double> q;
    std::vector<double> ref;
    std::vector<double> cmd;
    std::vector<double> dob;
    bool faulted = false;
    uint32_t fault_mask = 0u;
    double overshoot_deg = 0.0;
    double load_peak_deg = 0.0;
    double loaded_ss_deg = 0.0;
    double sine_rms_deg = 0.0;
    double hold_du_mNm = 0.0;
    double sat_pct = 0.0;
    double tail_pp_deg = 0.0;
};

enum class Scenario { NominalStep, Sine2Hz, Step45Fric };

SimResult run_closed_loop(flex_ctrl_mode_t mode,
                          bool use_q20,
                          Scenario scen,
                          PlantParams pp = {},
                          int quant_bits = 0,
                          double noise_std = 0.0,
                          uint32_t seed = 42u)
{
    flex_joint_cfg_t cfg{};
    flex_joint_default_config(&cfg, mode);
    cfg.use_pos_diff_motor_vel = (quant_bits > 0 || noise_std > 0.0);
    flex_joint_ctx_t ctx{};
    EXPECT_TRUE(flex_joint_init(&ctx, &cfg));
    EXPECT_TRUE(flex_joint_arm(&ctx));

    constexpr int kTicks = 2001;
    SimResult res;
    res.q.resize(kTicks);
    res.ref.resize(kTicks);
    res.cmd.resize(kTicks);
    res.dob.resize(kTicks);

    Vec5 x{};
    double u_held = 0.0;
    std::mt19937 rng(seed);
    std::normal_distribution<double> gauss(0.0, noise_std > 0.0 ? noise_std : 1.0);
    const double q_step = quant_bits > 0 ? (2.0 * kPi / static_cast<double>(1 << quant_bits)) : 0.0;
    int sat_cnt = 0;

    for (int k = 0; k < kTicks; ++k) {
        double t = k * kTs;
        double ref = 0.0, ref_v = 0.0, load_t = 0.0;
        if (scen == Scenario::NominalStep) {
            ref = (t >= 0.1 - 1e-9) ? (8.0 * kDeg2Rad) : 0.0;
            load_t = (t >= 0.8 - 1e-9) ? 0.12 : 0.0;
        } else if (scen == Scenario::Sine2Hz) {
            double amp = 4.0 * kDeg2Rad;
            double w = 2.0 * kPi * 2.0;
            ref = amp * std::sin(w * t);
            ref_v = amp * w * std::cos(w * t);
        } else {
            ref = (t >= 0.1 - 1e-9) ? (45.0 * kDeg2Rad) : 0.0;
            load_t = (t >= 1.0 - 1e-9) ? 0.12 : 0.0;
        }

        double ym = x[0], yq = x[2];
        if (noise_std > 0.0) {
            ym += gauss(rng);
            yq += gauss(rng);
        }
        if (q_step > 0.0) {
            ym = std::round(ym / q_step) * q_step;
            yq = std::round(yq / q_step) * q_step;
        }

        flex_joint_input_t in{};
        in.ref_rad = static_cast<float>(ref);
        in.ref_vel_rad_s = static_cast<float>(ref_v);
        in.theta_m_rad = static_cast<float>(ym);
        in.omega_m_ideal_rad_s = static_cast<float>(x[1]);
        in.q_rad = static_cast<float>(yq);
        in.seq = static_cast<uint32_t>(k);
        in.check_seq = true;

        flex_joint_output_t out = use_q20 ? flex_joint_step_q20(&ctx, &in)
                                          : flex_joint_step_f32(&ctx, &in);
        if (out.state == FLEX_STATE_FAULT) {
            res.faulted = true;
            res.fault_mask = out.fault_mask;
            break;
        }
        res.q[k] = x[2];
        res.ref[k] = ref;
        res.cmd[k] = u_held;
        res.dob[k] = static_cast<double>(out.tau_d_est_Nm);
        if (std::fabs(u_held) >= 0.18 - 1e-6) {
            sat_cnt++;
        }

        if (k < kTicks - 1) {
            rk4_step_1ms(x, u_held, load_t, pp);
        }
        u_held = static_cast<double>(out.u_cmd_Nm);
    }

    if (!res.faulted) {
        double max_os = 0.0;
        int os_end = (scen == Scenario::Step45Fric) ? 1000 : 800;
        for (int k = 100; k < os_end; ++k) {
            max_os = std::max(max_os, res.q[k] - res.ref[k]);
        }
        res.overshoot_deg = max_os * kRad2Deg;

        double max_ld = 0.0;
        for (int k = 800; k < 1400; ++k) {
            max_ld = std::max(max_ld, std::fabs(res.q[k] - res.ref[k]));
        }
        res.load_peak_deg = max_ld * kRad2Deg;

        double sum_ss = 0.0, qmin = 1e9, qmax = -1e9;
        for (int k = 1800; k < kTicks; ++k) {
            double e = res.q[k] - res.ref[k];
            sum_ss += -e;
            qmin = std::min(qmin, e);
            qmax = std::max(qmax, e);
        }
        res.loaded_ss_deg = (sum_ss / (kTicks - 1800)) * kRad2Deg;
        res.tail_pp_deg = (qmax - qmin) * kRad2Deg;

        double sum_sq = 0.0;
        for (int k = 500; k < kTicks; ++k) {
            double e = res.q[k] - res.ref[k];
            sum_sq += e * e;
        }
        res.sine_rms_deg = std::sqrt(sum_sq / (kTicks - 500)) * kRad2Deg;

        double du_sq = 0.0;
        for (int k = 1401; k < kTicks; ++k) {
            double du = res.cmd[k] - res.cmd[k - 1];
            du_sq += du * du;
        }
        res.hold_du_mNm = std::sqrt(du_sq / (kTicks - 1401)) * 1000.0;
        res.sat_pct = 100.0 * static_cast<double>(sat_cnt) / static_cast<double>(kTicks);
    }
    return res;
}

} // namespace

/* --- 1. 基线严格复现与 C99 核一致性 --- */

TEST(FlexJointSIL, BaselineReproductionMatchesLegacyNumbers)
{
    auto m_pd = run_closed_loop(FLEX_MODE_MOTOR_PD, false, Scenario::NominalStep);
    auto d_pd = run_closed_loop(FLEX_MODE_DUAL_PD, false, Scenario::NominalStep);
    auto d_ad = run_closed_loop(FLEX_MODE_DUAL_AD, false, Scenario::NominalStep);

    ASSERT_FALSE(m_pd.faulted || d_pd.faulted || d_ad.faulted);
    EXPECT_NEAR(m_pd.overshoot_deg, 3.01, 0.08);
    EXPECT_NEAR(d_pd.overshoot_deg, 4.42, 0.08);
    EXPECT_NEAR(d_ad.overshoot_deg, 0.27, 0.05);
    EXPECT_NEAR(m_pd.loaded_ss_deg, 2.52, 0.05);
    EXPECT_NEAR(d_pd.loaded_ss_deg, 1.36, 0.05);
    EXPECT_NEAR(d_ad.loaded_ss_deg, 1.38, 0.05);
}

TEST(FlexJointSIL, BaselineInertia1p5xMatchesLegacy)
{
    PlantParams p15;
    p15.jl = 1.5 * kJlNom;
    auto d_pd = run_closed_loop(FLEX_MODE_DUAL_PD, false, Scenario::NominalStep, p15);
    auto d_ad = run_closed_loop(FLEX_MODE_DUAL_AD, false, Scenario::NominalStep, p15);
    EXPECT_NEAR(d_pd.overshoot_deg, 5.16, 0.08);
    EXPECT_NEAR(d_ad.overshoot_deg, 0.39, 0.06);
}

/* --- 2. 升级控制器核心性能与精度验证 --- */

TEST(FlexJointSIL, UpgradedObsAdDobEliminatesLoadedStaticErrorAndKeepsLowOvershoot)
{
    auto obs = run_closed_loop(FLEX_MODE_DUAL_OBS_AD_DOB, false, Scenario::NominalStep);
    ASSERT_FALSE(obs.faulted);
    EXPECT_LT(obs.overshoot_deg, 0.45);
    EXPECT_LT(obs.load_peak_deg, 1.55);
    EXPECT_NEAR(obs.loaded_ss_deg, 0.0, 0.02);
    /* 验证 GMDOB 物理估出真实 0.12 N·m 外部负载 */
    EXPECT_NEAR(obs.dob.back(), 0.12, 0.005);
}

TEST(FlexJointSIL, UpgradedObsAdDobSolves2HzSineDegradation)
{
    auto d_pd = run_closed_loop(FLEX_MODE_DUAL_PD, false, Scenario::Sine2Hz);
    auto d_ad = run_closed_loop(FLEX_MODE_DUAL_AD, false, Scenario::Sine2Hz);
    auto obs = run_closed_loop(FLEX_MODE_DUAL_OBS_AD_DOB, false, Scenario::Sine2Hz);

    /* 原绝对速度阻尼把 2 Hz 正弦从 1.27° 恶化到 ~2.00°；升级版压至 < 0.38° */
    EXPECT_GT(d_ad.sine_rms_deg, 1.80);
    EXPECT_LT(obs.sine_rms_deg, 0.38);
    EXPECT_LT(obs.sine_rms_deg, d_pd.sine_rms_deg * 0.35);
}

TEST(FlexJointSIL, UpgradedInertia1p5xRemainsWellDamped)
{
    PlantParams p15;
    p15.jl = 1.5 * kJlNom;
    auto obs = run_closed_loop(FLEX_MODE_DUAL_OBS_AD_DOB, false, Scenario::NominalStep, p15);
    ASSERT_FALSE(obs.faulted);
    EXPECT_LT(obs.overshoot_deg, 0.65);
    EXPECT_NEAR(obs.loaded_ss_deg, 0.0, 0.02);
}

TEST(FlexJointSIL, NotchImprovesNominalSlightlyButLosesToObserverDob)
{
    auto notch = run_closed_loop(FLEX_MODE_DUAL_NOTCH, false, Scenario::NominalStep);
    auto obs = run_closed_loop(FLEX_MODE_DUAL_OBS_AD_DOB, false, Scenario::NominalStep);
    ASSERT_FALSE(notch.faulted || obs.faulted);
    EXPECT_LT(notch.overshoot_deg, 4.42);
    EXPECT_LT(obs.overshoot_deg, notch.overshoot_deg * 0.2);
}

/* --- 3. 浮点 float32 与 Q20 纯整数定点双后端一致性 --- */

TEST(FlexJointSIL, Float32AndQ20FixedPointCloseParityAcrossAllModes)
{
    const std::array<flex_ctrl_mode_t, 5> modes = {
        FLEX_MODE_MOTOR_PD, FLEX_MODE_DUAL_PD, FLEX_MODE_DUAL_AD,
        FLEX_MODE_DUAL_NOTCH, FLEX_MODE_DUAL_OBS_AD_DOB
    };
    for (auto m : modes) {
        auto rf = run_closed_loop(m, false, Scenario::NominalStep);
        auto rq = run_closed_loop(m, true, Scenario::NominalStep);
        ASSERT_FALSE(rf.faulted || rq.faulted);
        double max_q_diff = 0.0;
        double max_u_diff = 0.0;
        for (size_t k = 0; k < rf.q.size(); ++k) {
            max_q_diff = std::max(max_q_diff, std::fabs(rf.q[k] - rq.q[k]));
            max_u_diff = std::max(max_u_diff, std::fabs(rf.cmd[k] - rq.cmd[k]));
        }
        EXPECT_LT(max_q_diff, 5e-4) << "Mode " << static_cast<int>(m);
        EXPECT_LT(max_u_diff, 5e-4) << "Mode " << static_cast<int>(m);
    }
}

/* --- 4. 非理想硬件约束：14-bit 量化抖振、45° 饱和 + 库仑摩擦、49 点 2D 失配网格 --- */

TEST(FlexJointSIL, Quantization14BitNoiseSuppressesTorqueChattering)
{
    const double q14 = 2.0 * kPi / 16384.0;
    auto ad_q14 = run_closed_loop(FLEX_MODE_DUAL_AD, false, Scenario::NominalStep, {}, 14, 0.5 * q14, 42u);
    auto obs_q14 = run_closed_loop(FLEX_MODE_DUAL_OBS_AD_DOB, false, Scenario::NominalStep, {}, 14, 0.5 * q14, 42u);
    ASSERT_FALSE(ad_q14.faulted || obs_q14.faulted);
    EXPECT_GT(ad_q14.hold_du_mNm, 10.0);
    EXPECT_LT(obs_q14.hold_du_mNm, ad_q14.hold_du_mNm * 0.45);
    EXPECT_LT(obs_q14.overshoot_deg, 0.60);
}

TEST(FlexJointSIL, LargeStep45DegSaturationAndCoulombFrictionNoWindup)
{
    PlantParams pf;
    pf.coulomb_load = 0.04;
    auto obs_f = run_closed_loop(FLEX_MODE_DUAL_OBS_AD_DOB, false, Scenario::Step45Fric, pf);
    auto obs_q = run_closed_loop(FLEX_MODE_DUAL_OBS_AD_DOB, true, Scenario::Step45Fric, pf);
    ASSERT_FALSE(obs_f.faulted || obs_q.faulted);
    EXPECT_GT(obs_f.sat_pct, 0.5); /* 确认真实触发 ±0.18 N·m 饱和 */
    EXPECT_LT(obs_f.overshoot_deg, 2.0);
    EXPECT_NEAR(obs_f.loaded_ss_deg, 0.0, 0.25); /* 抗饱和且显著抑制 0.12 负载 + 0.04 摩擦 (legacy 1.32°) */
    EXPECT_NEAR(obs_q.loaded_ss_deg, 0.0, 0.30);
}

TEST(FlexJointSIL, Robustness2DMismatchGrid49PointsAllStable)
{
    const double q14 = 2.0 * kPi / 16384.0;
    int obs_stable = 0;
    int notch_stable = 0;
    for (int i = 0; i < 7; ++i) {
        double js = 0.5 + (2.0 * i) / 6.0;
        for (int j = 0; j < 7; ++j) {
            double ks = 0.6 + (0.8 * j) / 6.0;
            PlantParams pg;
            pg.jl = js * kJlNom;
            pg.ks = ks * kKsNom;
            auto ro = run_closed_loop(FLEX_MODE_DUAL_OBS_AD_DOB, false, Scenario::NominalStep, pg, 14, 0.25 * q14, 7u);
            if (!ro.faulted && ro.overshoot_deg < 6.0 && ro.tail_pp_deg < 0.8) {
                obs_stable++;
            }
            auto rn = run_closed_loop(FLEX_MODE_DUAL_NOTCH, false, Scenario::NominalStep, pg, 14, 0.25 * q14, 7u);
            if (!rn.faulted && rn.overshoot_deg < 6.0 && rn.tail_pp_deg < 0.8) {
                notch_stable++;
            }
        }
    }
    EXPECT_EQ(obs_stable, 49);
    EXPECT_LT(notch_stable, obs_stable); /* 固定频点陷波在刚度/惯量漂移时显著退化 */
}

/* --- 5. 安全状态机与异常输入防呆（NaN/Inf/跳变/断连/锁存恢复/斜率限幅） --- */

TEST(FlexJointSafety, InvalidConfigRejectedAndLatched)
{
    flex_joint_cfg_t cfg{};
    flex_joint_default_config(&cfg, FLEX_MODE_DUAL_OBS_AD_DOB);
    cfg.ratio = 0.0f;
    flex_joint_ctx_t ctx{};
    EXPECT_FALSE(flex_joint_init(&ctx, &cfg));
    EXPECT_EQ(ctx.state, FLEX_STATE_FAULT);
    EXPECT_NE(ctx.fault_mask & FLEX_FAULT_INVALID_CFG, 0u);
    EXPECT_FALSE(flex_joint_clear_fault(&ctx));
    EXPECT_FALSE(flex_joint_arm(&ctx));
}

TEST(FlexJointSafety, RejectsStepWhenNotArmed)
{
    flex_joint_cfg_t cfg{};
    flex_joint_default_config(&cfg, FLEX_MODE_DUAL_OBS_AD_DOB);
    flex_joint_ctx_t ctx{};
    ASSERT_TRUE(flex_joint_init(&ctx, &cfg));
    flex_joint_input_t in{};
    auto out = flex_joint_step_f32(&ctx, &in);
    EXPECT_EQ(out.u_cmd_Nm, 0.0f);
    EXPECT_EQ(out.state, FLEX_STATE_READY);
    EXPECT_NE(out.fault_mask & FLEX_FAULT_NOT_ARMED, 0u);
}

TEST(FlexJointSafety, NanAndInfBlockedBeforeClampAndLatched)
{
    const float bad_vals[] = {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity()
    };
    for (float bad : bad_vals) {
        flex_joint_cfg_t cfg{};
        flex_joint_default_config(&cfg, FLEX_MODE_DUAL_OBS_AD_DOB);
        flex_joint_ctx_t ctx{};
        ASSERT_TRUE(flex_joint_init(&ctx, &cfg));
        ASSERT_TRUE(flex_joint_arm(&ctx));

        flex_joint_input_t in{};
        in.ref_rad = bad;
        auto out = flex_joint_step_f32(&ctx, &in);
        EXPECT_EQ(out.state, FLEX_STATE_FAULT);
        EXPECT_NE(out.fault_mask & FLEX_FAULT_NON_FINITE, 0u);
        EXPECT_EQ(out.u_cmd_Nm, 0.0f);

        /* 故障必须锁存：后续喂正常值也不能自动恢复输出 */
        in.ref_rad = 0.1f;
        auto out2 = flex_joint_step_f32(&ctx, &in);
        EXPECT_EQ(out2.state, FLEX_STATE_FAULT);
        EXPECT_EQ(out2.u_cmd_Nm, 0.0f);

        /* 显式清故障并重新 arm 后恢复正常 */
        EXPECT_TRUE(flex_joint_clear_fault(&ctx));
        EXPECT_EQ(ctx.state, FLEX_STATE_READY);
        EXPECT_TRUE(flex_joint_arm(&ctx));
        auto out3 = flex_joint_step_f32(&ctx, &in);
        EXPECT_EQ(out3.state, FLEX_STATE_RUN);
        EXPECT_GT(out3.u_cmd_Nm, 0.0f);
    }
}

TEST(FlexJointSafety, EncoderJumpTripsFaultInBothF32AndQ20)
{
    for (bool use_q20 : {false, true}) {
        flex_joint_cfg_t cfg{};
        flex_joint_default_config(&cfg, FLEX_MODE_DUAL_OBS_AD_DOB);
        flex_joint_ctx_t ctx{};
        ASSERT_TRUE(flex_joint_init(&ctx, &cfg));
        ASSERT_TRUE(flex_joint_arm(&ctx));

        flex_joint_input_t in{};
        in.seq = 1u; in.check_seq = true;
        auto o1 = use_q20 ? flex_joint_step_q20(&ctx, &in) : flex_joint_step_f32(&ctx, &in);
        EXPECT_EQ(o1.state, FLEX_STATE_RUN);

        in.seq = 2u; in.q_rad = 0.25f; /* > 0.15 rad/ms 物理跳变上限 */
        auto o2 = use_q20 ? flex_joint_step_q20(&ctx, &in) : flex_joint_step_f32(&ctx, &in);
        EXPECT_EQ(o2.state, FLEX_STATE_FAULT);
        EXPECT_NE(o2.fault_mask & FLEX_FAULT_ENC_JUMP, 0u);
        EXPECT_EQ(o2.u_cmd_Nm, 0.0f);
    }
}

TEST(FlexJointSafety, StaleEncoderSequenceTripsAfterThreshold)
{
    flex_joint_cfg_t cfg{};
    flex_joint_default_config(&cfg, FLEX_MODE_DUAL_OBS_AD_DOB);
    cfg.max_stale_ticks = 3u;
    flex_joint_ctx_t ctx{};
    ASSERT_TRUE(flex_joint_init(&ctx, &cfg));
    ASSERT_TRUE(flex_joint_arm(&ctx));

    flex_joint_input_t in{};
    in.seq = 10u; in.check_seq = true;
    EXPECT_EQ(flex_joint_step_f32(&ctx, &in).state, FLEX_STATE_RUN); /* init */
    EXPECT_EQ(flex_joint_step_f32(&ctx, &in).state, FLEX_STATE_RUN); /* stale 1 */
    EXPECT_EQ(flex_joint_step_f32(&ctx, &in).state, FLEX_STATE_RUN); /* stale 2 */
    auto o = flex_joint_step_f32(&ctx, &in);                         /* stale 3 -> FAULT */
    EXPECT_EQ(o.state, FLEX_STATE_FAULT);
    EXPECT_NE(o.fault_mask & FLEX_FAULT_ENC_STALE, 0u);
    EXPECT_EQ(o.u_cmd_Nm, 0.0f);
}

TEST(FlexJointSafety, SlewRateLimiterBoundsPerTickDelta)
{
    flex_joint_cfg_t cfg{};
    flex_joint_default_config(&cfg, FLEX_MODE_DUAL_OBS_AD_DOB);
    cfg.slew_limit_Nm_per_tick = 0.02f;
    flex_joint_ctx_t ctx{};
    ASSERT_TRUE(flex_joint_init(&ctx, &cfg));
    ASSERT_TRUE(flex_joint_arm(&ctx));

    flex_joint_input_t in{};
    in.ref_rad = 0.5f;
    auto o1 = flex_joint_step_f32(&ctx, &in);
    EXPECT_LE(std::fabs(o1.u_cmd_Nm), 0.020001f);
    auto o2 = flex_joint_step_f32(&ctx, &in);
    EXPECT_LE(std::fabs(o2.u_cmd_Nm - o1.u_cmd_Nm), 0.020001f);
}

/* --- 6. PIL 串口二进制协议编解码、CRC16 与流式抗破坏测试 --- */

TEST(FlexPilProtocol, RequestAndResponseRoundTripExact)
{
    flex_pil_req_t req{};
    req.msg_type = FLEX_PIL_MSG_STEP_Q20;
    req.mode_flags = 0x14u;
    req.seq = 123456u;
    req.ref_rad = 0.13962634f;
    req.ref_vel_rad_s = -0.875f;
    req.theta_m_rad = 1.117f;
    req.omega_m_rad_s = 12.34f;
    req.q_rad = 0.1391f;

    uint8_t raw_req[FLEX_PIL_REQ_SIZE];
    flex_pil_encode_req(&req, raw_req);
    flex_pil_req_t dec_req{};
    ASSERT_TRUE(flex_pil_decode_req(raw_req, &dec_req));
    EXPECT_EQ(dec_req.msg_type, req.msg_type);
    EXPECT_EQ(dec_req.mode_flags, req.mode_flags);
    EXPECT_EQ(dec_req.seq, req.seq);
    EXPECT_FLOAT_EQ(dec_req.ref_rad, req.ref_rad);
    EXPECT_FLOAT_EQ(dec_req.q_rad, req.q_rad);

    flex_pil_rsp_t rsp{};
    rsp.msg_type = FLEX_PIL_MSG_STEP_Q20;
    rsp.state_flags = 0x12u;
    rsp.seq = 123456u;
    rsp.u_cmd_Nm = -0.175f;
    rsp.q_dot_est_rad_s = 2.5f;
    rsp.tau_d_est_Nm = 0.119f;
    rsp.fault_mask = 0u;
    rsp.dwt_cycles = 1120u;
    rsp.stack_peak_bytes = 512u;

    uint8_t raw_rsp[FLEX_PIL_RSP_SIZE];
    flex_pil_encode_rsp(&rsp, raw_rsp);
    flex_pil_rsp_t dec_rsp{};
    ASSERT_TRUE(flex_pil_decode_rsp(raw_rsp, &dec_rsp));
    EXPECT_EQ(dec_rsp.seq, rsp.seq);
    EXPECT_FLOAT_EQ(dec_rsp.u_cmd_Nm, rsp.u_cmd_Nm);
    EXPECT_EQ(dec_rsp.dwt_cycles, 1120u);
    EXPECT_EQ(dec_rsp.stack_peak_bytes, 512u);
}

TEST(FlexPilProtocol, StreamDecoderHandlesGarbageBitFlipAndStickyFrames)
{
    flex_pil_req_t req1{};
    req1.msg_type = FLEX_PIL_MSG_STEP_F32;
    req1.seq = 77u;
    req1.ref_rad = 0.2f;
    flex_pil_req_t req2 = req1;
    req2.seq = 78u;
    req2.ref_rad = -0.3f;

    uint8_t bad_frame[FLEX_PIL_REQ_SIZE];
    uint8_t good1[FLEX_PIL_REQ_SIZE];
    uint8_t good2[FLEX_PIL_REQ_SIZE];
    flex_pil_encode_req(&req1, bad_frame);
    bad_frame[10] ^= 0x04u; /* 注入单比特翻转 */
    flex_pil_encode_req(&req1, good1);
    flex_pil_encode_req(&req2, good2);

    std::vector<uint8_t> stream = {0x00u, 0xAAu, 0xAAu, 0x11u}; /* 虚假帧头噪声前缀 */
    stream.insert(stream.end(), bad_frame, bad_frame + FLEX_PIL_REQ_SIZE);
    stream.insert(stream.end(), good1, good1 + FLEX_PIL_REQ_SIZE);
    stream.insert(stream.end(), good2, good2 + FLEX_PIL_REQ_SIZE);

    flex_pil_req_decoder_t dec;
    flex_pil_req_decoder_init(&dec);
    std::vector<uint32_t> decoded_seqs;
    flex_pil_req_t out{};
    for (uint8_t b : stream) {
        if (flex_pil_req_decoder_feed(&dec, b, &out)) {
            decoded_seqs.push_back(out.seq);
        }
    }
    ASSERT_EQ(decoded_seqs.size(), 2u);
    EXPECT_EQ(decoded_seqs[0], 77u);
    EXPECT_EQ(decoded_seqs[1], 78u);
    EXPECT_GE(dec.crc_errors, 1u);
    EXPECT_EQ(dec.frames_ok, 2u);
}
