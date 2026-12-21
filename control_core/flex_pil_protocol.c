#include "flex_pil_protocol.h"

#include <string.h>

static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t get_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint32_t)p[0] | (((uint32_t)p[1]) << 8));
}

static void put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t get_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void put_f32_le(uint8_t *p, float v)
{
    uint32_t raw = 0u;
    memcpy(&raw, &v, sizeof(raw));
    put_u32_le(p, raw);
}

static float get_f32_le(const uint8_t *p)
{
    uint32_t raw = get_u32_le(p);
    float v = 0.0f;
    memcpy(&v, &raw, sizeof(v));
    return v;
}

uint16_t flex_pil_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint16_t)(((uint32_t)data[i]) << 8);
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((((uint32_t)crc) << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(((uint32_t)crc) << 1);
            }
        }
    }
    return crc;
}

void flex_pil_encode_req(const flex_pil_req_t *req, uint8_t out[FLEX_PIL_REQ_SIZE])
{
    out[0] = FLEX_PIL_REQ_SYNC0;
    out[1] = FLEX_PIL_REQ_SYNC1;
    out[2] = req->msg_type;
    out[3] = req->mode_flags;
    put_u32_le(&out[4], req->seq);
    put_f32_le(&out[8], req->ref_rad);
    put_f32_le(&out[12], req->ref_vel_rad_s);
    put_f32_le(&out[16], req->theta_m_rad);
    put_f32_le(&out[20], req->omega_m_rad_s);
    put_f32_le(&out[24], req->q_rad);
    put_u16_le(&out[28], flex_pil_crc16(out, FLEX_PIL_REQ_SIZE - 2u));
}

bool flex_pil_decode_req(const uint8_t raw[FLEX_PIL_REQ_SIZE], flex_pil_req_t *req)
{
    if (raw[0] != FLEX_PIL_REQ_SYNC0 || raw[1] != FLEX_PIL_REQ_SYNC1) {
        return false;
    }
    uint16_t expected = flex_pil_crc16(raw, FLEX_PIL_REQ_SIZE - 2u);
    if (get_u16_le(&raw[28]) != expected) {
        return false;
    }
    req->msg_type = raw[2];
    req->mode_flags = raw[3];
    req->seq = get_u32_le(&raw[4]);
    req->ref_rad = get_f32_le(&raw[8]);
    req->ref_vel_rad_s = get_f32_le(&raw[12]);
    req->theta_m_rad = get_f32_le(&raw[16]);
    req->omega_m_rad_s = get_f32_le(&raw[20]);
    req->q_rad = get_f32_le(&raw[24]);
    return true;
}

void flex_pil_encode_rsp(const flex_pil_rsp_t *rsp, uint8_t out[FLEX_PIL_RSP_SIZE])
{
    out[0] = FLEX_PIL_RSP_SYNC0;
    out[1] = FLEX_PIL_RSP_SYNC1;
    out[2] = rsp->msg_type;
    out[3] = rsp->state_flags;
    put_u32_le(&out[4], rsp->seq);
    put_f32_le(&out[8], rsp->u_cmd_Nm);
    put_f32_le(&out[12], rsp->q_dot_est_rad_s);
    put_f32_le(&out[16], rsp->tau_d_est_Nm);
    put_u32_le(&out[20], rsp->fault_mask);
    put_u32_le(&out[24], rsp->dwt_cycles);
    put_u16_le(&out[28], rsp->stack_peak_bytes);
    put_u16_le(&out[30], flex_pil_crc16(out, FLEX_PIL_RSP_SIZE - 2u));
}

bool flex_pil_decode_rsp(const uint8_t raw[FLEX_PIL_RSP_SIZE], flex_pil_rsp_t *rsp)
{
    if (raw[0] != FLEX_PIL_RSP_SYNC0 || raw[1] != FLEX_PIL_RSP_SYNC1) {
        return false;
    }
    uint16_t expected = flex_pil_crc16(raw, FLEX_PIL_RSP_SIZE - 2u);
    if (get_u16_le(&raw[30]) != expected) {
        return false;
    }
    rsp->msg_type = raw[2];
    rsp->state_flags = raw[3];
    rsp->seq = get_u32_le(&raw[4]);
    rsp->u_cmd_Nm = get_f32_le(&raw[8]);
    rsp->q_dot_est_rad_s = get_f32_le(&raw[12]);
    rsp->tau_d_est_Nm = get_f32_le(&raw[16]);
    rsp->fault_mask = get_u32_le(&raw[20]);
    rsp->dwt_cycles = get_u32_le(&raw[24]);
    rsp->stack_peak_bytes = get_u16_le(&raw[28]);
    return true;
}

void flex_pil_req_decoder_init(flex_pil_req_decoder_t *dec)
{
    memset(dec, 0, sizeof(*dec));
}

bool flex_pil_req_decoder_feed(flex_pil_req_decoder_t *dec, uint8_t byte, flex_pil_req_t *out)
{
    if (dec->count == 0u) {
        if (byte == FLEX_PIL_REQ_SYNC0) {
            dec->buf[0] = byte;
            dec->count = 1u;
        }
        return false;
    }
    if (dec->count == 1u) {
        if (byte == FLEX_PIL_REQ_SYNC1) {
            dec->buf[1] = byte;
            dec->count = 2u;
        } else if (byte != FLEX_PIL_REQ_SYNC0) {
            dec->count = 0u;
        }
        return false;
    }

    dec->buf[dec->count++] = byte;
    if (dec->count < FLEX_PIL_REQ_SIZE) {
        return false;
    }

    if (flex_pil_decode_req(dec->buf, out)) {
        dec->count = 0u;
        dec->frames_ok++;
        return true;
    }

    /* CRC 失败：在缓冲区中向后滑窗寻找下一个合法帧头，绝不丢弃后续潜在有效帧。 */
    dec->crc_errors++;
    for (uint8_t i = 1u; i < FLEX_PIL_REQ_SIZE; ++i) {
        if (dec->buf[i] == FLEX_PIL_REQ_SYNC0) {
            uint8_t rem = (uint8_t)(FLEX_PIL_REQ_SIZE - i);
            if (rem >= 2u && dec->buf[i + 1u] != FLEX_PIL_REQ_SYNC1) {
                continue;
            }
            memmove(dec->buf, &dec->buf[i], rem);
            dec->count = rem;
            return false;
        }
    }
    dec->count = 0u;
    return false;
}

void flex_pil_rsp_decoder_init(flex_pil_rsp_decoder_t *dec)
{
    memset(dec, 0, sizeof(*dec));
}

bool flex_pil_rsp_decoder_feed(flex_pil_rsp_decoder_t *dec, uint8_t byte, flex_pil_rsp_t *out)
{
    if (dec->count == 0u) {
        if (byte == FLEX_PIL_RSP_SYNC0) {
            dec->buf[0] = byte;
            dec->count = 1u;
        }
        return false;
    }
    if (dec->count == 1u) {
        if (byte == FLEX_PIL_RSP_SYNC1) {
            dec->buf[1] = byte;
            dec->count = 2u;
        } else if (byte != FLEX_PIL_RSP_SYNC0) {
            dec->count = 0u;
        }
        return false;
    }

    dec->buf[dec->count++] = byte;
    if (dec->count < FLEX_PIL_RSP_SIZE) {
        return false;
    }

    if (flex_pil_decode_rsp(dec->buf, out)) {
        dec->count = 0u;
        dec->frames_ok++;
        return true;
    }

    dec->crc_errors++;
    for (uint8_t i = 1u; i < FLEX_PIL_RSP_SIZE; ++i) {
        if (dec->buf[i] == FLEX_PIL_RSP_SYNC0) {
            uint8_t rem = (uint8_t)(FLEX_PIL_RSP_SIZE - i);
            if (rem >= 2u && dec->buf[i + 1u] != FLEX_PIL_RSP_SYNC1) {
                continue;
            }
            memmove(dec->buf, &dec->buf[i], rem);
            dec->count = rem;
            return false;
        }
    }
    dec->count = 0u;
    return false;
}
