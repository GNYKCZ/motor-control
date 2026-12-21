#ifndef FLEX_PIL_PROTOCOL_H
#define FLEX_PIL_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * PC <-> STM32F103 串口二进制 PIL（处理器在环）与 WCET 基准通信协议。
 * 所有多字节字段严格采用显式小端字节序打包/解包（绝不做 packed 结构体强转，零 UB），
 * 尾部附 CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF) 校验。
 */

#define FLEX_PIL_REQ_SYNC0 0xAAu
#define FLEX_PIL_REQ_SYNC1 0x55u
#define FLEX_PIL_RSP_SYNC0 0x55u
#define FLEX_PIL_RSP_SYNC1 0xAAu

#define FLEX_PIL_REQ_SIZE  30u
#define FLEX_PIL_RSP_SIZE  32u

typedef enum {
    FLEX_PIL_MSG_STEP_F32 = 1u,  /* 执行一拍 float32 控制并回传 DWT 周期 */
    FLEX_PIL_MSG_STEP_Q20 = 2u,  /* 执行一拍 Q20 定点控制并回传 DWT 周期 */
    FLEX_PIL_MSG_RESET    = 3u,  /* 重置状态机、清故障并切换模式 */
    FLEX_PIL_MSG_BENCH    = 4u   /* 运行片上 1 kHz 周期自测（返回 WCET 与栈水位） */
} flex_pil_msg_type_t;

typedef struct {
    uint8_t msg_type;
    uint8_t mode_flags;   /* 低 4 位: flex_ctrl_mode_t; bit4: use_pos_diff_motor_vel */
    uint32_t seq;
    float ref_rad;
    float ref_vel_rad_s;
    float theta_m_rad;
    float omega_m_rad_s;
    float q_rad;
} flex_pil_req_t;

typedef struct {
    uint8_t msg_type;
    uint8_t state_flags;  /* 低 4 位: flex_ctrl_state_t; bit4: saturated */
    uint32_t seq;
    float u_cmd_Nm;
    float q_dot_est_rad_s;
    float tau_d_est_Nm;
    uint32_t fault_mask;
    uint32_t dwt_cycles;
    uint16_t stack_peak_bytes;
} flex_pil_rsp_t;

typedef struct {
    uint8_t buf[FLEX_PIL_REQ_SIZE];
    uint8_t count;
    uint32_t crc_errors;
    uint32_t frames_ok;
} flex_pil_req_decoder_t;

typedef struct {
    uint8_t buf[FLEX_PIL_RSP_SIZE];
    uint8_t count;
    uint32_t crc_errors;
    uint32_t frames_ok;
} flex_pil_rsp_decoder_t;

uint16_t flex_pil_crc16(const uint8_t *data, size_t len);

void flex_pil_encode_req(const flex_pil_req_t *req, uint8_t out[FLEX_PIL_REQ_SIZE]);
bool flex_pil_decode_req(const uint8_t raw[FLEX_PIL_REQ_SIZE], flex_pil_req_t *req);

void flex_pil_encode_rsp(const flex_pil_rsp_t *rsp, uint8_t out[FLEX_PIL_RSP_SIZE]);
bool flex_pil_decode_rsp(const uint8_t raw[FLEX_PIL_RSP_SIZE], flex_pil_rsp_t *rsp);

void flex_pil_req_decoder_init(flex_pil_req_decoder_t *dec);
bool flex_pil_req_decoder_feed(flex_pil_req_decoder_t *dec, uint8_t byte, flex_pil_req_t *out);

void flex_pil_rsp_decoder_init(flex_pil_rsp_decoder_t *dec);
bool flex_pil_rsp_decoder_feed(flex_pil_rsp_decoder_t *dec, uint8_t byte, flex_pil_rsp_t *out);

#ifdef __cplusplus
}
#endif

#endif /* FLEX_PIL_PROTOCOL_H */
