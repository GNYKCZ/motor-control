/* Firmware version: 21-22-50 | 2026-12-21 22:50 Asia/Shanghai */
#include "board_pil.h"
#include "flex_joint_ctrl.h"
#include "flex_pil_protocol.h"

#include <stdint.h>

#define BOARD_FIRMWARE_VERSION "21-22-50"
#define BENCH_TICKS 2000u

typedef struct {
    uint32_t f32_avg_cycles;
    uint32_t f32_wcet_cycles;
    uint32_t q20_avg_cycles;
    uint32_t q20_wcet_cycles;
    uint16_t stack_peak_bytes;
} bench_summary_t;

static flex_joint_ctx_t g_ctx;
static flex_pil_req_decoder_t g_rx_dec;

static volatile uint32_t g_bench_count = 0u;
static volatile uint32_t g_bench_sum_cycles = 0u;
static volatile uint32_t g_bench_max_cycles = 0u;
static volatile bool g_bench_use_q20 = false;
static volatile bool g_bench_done = false;
static volatile int32_t g_bench_sink = 0;

static void append_u32(char **p, uint32_t val)
{
    char tmp[12];
    int n = 0;
    if (val == 0u) {
        tmp[n++] = '0';
    } else {
        while (val > 0u) {
            tmp[n++] = (char)('0' + (val % 10u));
            val /= 10u;
        }
    }
    while (n > 0) {
        *(*p)++ = tmp[--n];
    }
}

static void append_str(char **p, const char *s)
{
    while (*s != '\0') {
        *(*p)++ = *s++;
    }
}

static void bench_tim2_tick(void)
{
    uint32_t k = g_bench_count;
    if (k >= BENCH_TICKS) {
        g_bench_done = true;
        return;
    }

    uint32_t c0, c1;
    if (!g_bench_use_q20) {
        flex_joint_input_t in;
        in.ref_rad = (k >= 100u) ? 0.13962634f : 0.0f;
        in.ref_vel_rad_s = 0.0f;
        in.theta_m_rad = (float)(k & 0xFFu) * 0.002f;
        in.omega_m_ideal_rad_s = 0.0f;
        in.q_rad = (float)(k & 0xFFu) * 0.00024f;
        in.seq = k;
        in.check_seq = true;

        c0 = board_pil_dwt_cycles();
        flex_joint_output_t out = flex_joint_step_f32(&g_ctx, &in);
        c1 = board_pil_dwt_cycles();
        g_bench_sink = (int32_t)(out.u_cmd_Nm * 1000.0f);
    } else {
        int32_t ref_q20 = (k >= 100u) ? 146409 : 0; /* ~8 deg in Q20 */
        int32_t ym_q20 = (int32_t)(k & 0xFFu) * 2097;
        int32_t yq_q20 = (int32_t)(k & 0xFFu) * 252;
        int32_t qd_q20 = 0, dob_q20 = 0;

        c0 = board_pil_dwt_cycles();
        int32_t u_q20 = flex_joint_step_q20_raw(&g_ctx, ref_q20, 0, ym_q20, 0, yq_q20, &qd_q20, &dob_q20);
        c1 = board_pil_dwt_cycles();
        g_bench_sink = u_q20 ^ qd_q20 ^ dob_q20;
    }

    uint32_t elapsed = c1 - c0;
    g_bench_sum_cycles += elapsed;
    if (elapsed > g_bench_max_cycles) {
        g_bench_max_cycles = elapsed;
    }
    g_bench_count = k + 1u;
    if (g_bench_count >= BENCH_TICKS) {
        g_bench_done = true;
    }
}

static void run_1khz_bench(bool use_q20, uint32_t *avg_out, uint32_t *wcet_out)
{
    flex_joint_cfg_t cfg;
    flex_joint_default_config(&cfg, FLEX_MODE_DUAL_OBS_AD_DOB);
    cfg.max_enc_jump_rad = 1.0f; /* 合成压测波形允许回绕 */
    (void)flex_joint_init(&g_ctx, &cfg);
    (void)flex_joint_arm(&g_ctx);

    g_bench_count = 0u;
    g_bench_sum_cycles = 0u;
    g_bench_max_cycles = 0u;
    g_bench_use_q20 = use_q20;
    g_bench_done = false;

    board_pil_tim2_1khz_start(bench_tim2_tick);
    while (!g_bench_done) {
    }
    board_pil_tim2_stop();

    *avg_out = g_bench_sum_cycles / BENCH_TICKS;
    *wcet_out = g_bench_max_cycles;
}

static bench_summary_t run_full_bench_and_print(void)
{
    bench_summary_t s;
    run_1khz_bench(false, &s.f32_avg_cycles, &s.f32_wcet_cycles);
    run_1khz_bench(true, &s.q20_avg_cycles, &s.q20_wcet_cycles);
    s.stack_peak_bytes = board_pil_stack_peak_bytes();

    char line[160];
    char *p = line;
    append_str(&p, "PIL_BENCH,F32_AVG="); append_u32(&p, s.f32_avg_cycles);
    append_str(&p, ",F32_WCET=");       append_u32(&p, s.f32_wcet_cycles);
    append_str(&p, ",Q20_AVG=");        append_u32(&p, s.q20_avg_cycles);
    append_str(&p, ",Q20_WCET=");       append_u32(&p, s.q20_wcet_cycles);
    append_str(&p, ",STACK_PEAK=");     append_u32(&p, s.stack_peak_bytes);
    append_str(&p, "\r\n");
    *p = '\0';
    board_pil_uart_puts(line);
    return s;
}

static void handle_pil_request(const flex_pil_req_t *req)
{
    flex_pil_rsp_t rsp;
    rsp.msg_type = req->msg_type;
    rsp.seq = req->seq;
    rsp.u_cmd_Nm = 0.0f;
    rsp.q_dot_est_rad_s = 0.0f;
    rsp.tau_d_est_Nm = 0.0f;
    rsp.fault_mask = 0u;
    rsp.dwt_cycles = 0u;
    rsp.state_flags = 0u;

    if (req->msg_type == FLEX_PIL_MSG_RESET) {
        flex_joint_cfg_t cfg;
        flex_ctrl_mode_t mode = (flex_ctrl_mode_t)(req->mode_flags & 0x0Fu);
        flex_joint_default_config(&cfg, mode);
        cfg.use_pos_diff_motor_vel = ((req->mode_flags & 0x10u) != 0u);
        bool ok = flex_joint_init(&g_ctx, &cfg) && flex_joint_arm(&g_ctx);
        rsp.state_flags = (uint8_t)g_ctx.state;
        rsp.fault_mask = ok ? g_ctx.fault_mask : (g_ctx.fault_mask | FLEX_FAULT_INVALID_CFG);
    } else if (req->msg_type == FLEX_PIL_MSG_BENCH) {
        bench_summary_t bs = run_full_bench_and_print();
        rsp.u_cmd_Nm = (float)bs.f32_wcet_cycles / 72.0f;  /* F32 WCET us */
        rsp.q_dot_est_rad_s = (float)bs.q20_wcet_cycles / 72.0f; /* Q20 WCET us */
        rsp.tau_d_est_Nm = (float)bs.f32_avg_cycles / 72.0f;
        rsp.dwt_cycles = bs.q20_avg_cycles;
        rsp.state_flags = (uint8_t)FLEX_STATE_READY;
    } else if (req->msg_type == FLEX_PIL_MSG_STEP_F32 || req->msg_type == FLEX_PIL_MSG_STEP_Q20) {
        flex_joint_input_t in;
        in.ref_rad = req->ref_rad;
        in.ref_vel_rad_s = req->ref_vel_rad_s;
        in.theta_m_rad = req->theta_m_rad;
        in.omega_m_ideal_rad_s = req->omega_m_rad_s;
        in.q_rad = req->q_rad;
        in.seq = req->seq;
        in.check_seq = true;

        uint32_t c0 = board_pil_dwt_cycles();
        flex_joint_output_t out = (req->msg_type == FLEX_PIL_MSG_STEP_Q20)
            ? flex_joint_step_q20(&g_ctx, &in)
            : flex_joint_step_f32(&g_ctx, &in);
        uint32_t c1 = board_pil_dwt_cycles();

        rsp.u_cmd_Nm = out.u_cmd_Nm;
        rsp.q_dot_est_rad_s = out.q_dot_est_rad_s;
        rsp.tau_d_est_Nm = out.tau_d_est_Nm;
        rsp.fault_mask = out.fault_mask;
        rsp.dwt_cycles = c1 - c0;
        rsp.state_flags = (uint8_t)(((uint8_t)out.state & 0x0Fu) | (out.saturated ? 0x10u : 0x00u));
    }

    rsp.stack_peak_bytes = board_pil_stack_peak_bytes();
    uint8_t tx_buf[FLEX_PIL_RSP_SIZE];
    flex_pil_encode_rsp(&rsp, tx_buf);
    board_pil_uart_write(tx_buf, FLEX_PIL_RSP_SIZE);
}

int main(void)
{
    board_pil_clock_init();
    board_pil_dwt_init();
    board_pil_uart_init(PIL_UART_BAUD);

    board_pil_uart_puts("FW1," BOARD_FIRMWARE_VERSION ",FLEX_JOINT_PIL_STM32F103C8\r\n");
    (void)run_full_bench_and_print();

    /* 上电自测后切回默认升级模式待命，进入二进制 CRC16 PIL 响应主循环 */
    flex_joint_cfg_t cfg;
    flex_joint_default_config(&cfg, FLEX_MODE_DUAL_OBS_AD_DOB);
    (void)flex_joint_init(&g_ctx, &cfg);
    (void)flex_joint_arm(&g_ctx);
    flex_pil_req_decoder_init(&g_rx_dec);

    uint8_t byte = 0u;
    flex_pil_req_t req;
    for (;;) {
        if (board_pil_uart_pop_rx(&byte)) {
            if (flex_pil_req_decoder_feed(&g_rx_dec, byte, &req)) {
                handle_pil_request(&req);
            }
        }
    }
}
