/**
 * @file proto.c
 * @brief 通信协议层实现: 校验 / 下行解析 / 上行封装
 */

#include "proto.h"
#include <stddef.h>     /* NULL */

/* ==================== 校验 ==================== */

uint8_t proto_checksum(const uint8_t *buf, uint16_t n)
{
    uint16_t sum = 0;
    if (buf == NULL) return 0;
    for (uint16_t i = 0; i < n; i++) sum += buf[i];
    return (uint8_t)(sum & 0xFF);
}

uint16_t proto_append_checksum(uint8_t *out, uint16_t len)
{
    out[len] = proto_checksum(out, len);
    return (uint16_t)(len + 1);
}

bool proto_verify_frame(const uint8_t *frame, uint16_t n)
{
    if (frame == NULL || n < 2u) return false;
    return proto_checksum(frame, (uint16_t)(n - 1u)) == frame[n - 1u];
}

/* ==================== 下行解析 ==================== */

bool proto_is_downlink_magic(uint8_t b)
{
    /* 0xAA 外设控制 / 0xCC 数据读取 */
    return b == PROTO_CTRL_MAGIC || b == PROTO_READ_MAGIC;
}

bool proto_parse_downlink(const uint8_t *in, uint16_t n,
                          uint8_t *magic, uint8_t *func,
                          const uint8_t **data, uint8_t *len)
{
    if (in == NULL || func == NULL || data == NULL || len == NULL) return false;
    if (n < PROTO_DL_OVERHEAD) return false;

    const uint8_t m = in[PROTO_DL_IDX_MAGIC];
    if (!proto_is_downlink_magic(m)) return false;

    const uint8_t l = in[PROTO_DL_IDX_LEN];
    if (n != (uint16_t)(PROTO_DL_OVERHEAD + l)) return false;   /* LEN 必须与帧长一致 */

    if (magic != NULL) *magic = m;
    *func = in[PROTO_DL_IDX_FUNC];
    *len  = l;
    *data = &in[PROTO_DL_IDX_DATA];
    return true;
}

/* ==================== 上行封装 ==================== */

uint16_t proto_pack_uplink(uint8_t *out, uint8_t dev, uint8_t func,
                           const uint8_t *payload, uint16_t n)
{
    if (out == NULL || n > PROTO_UL_MAX_DATA) return 0;

    uint16_t i = 0;
    out[i++] = PROTO_UPLINK_MAGIC_V2;
    out[i++] = dev;
    out[i++] = func;
    out[i++] = (uint8_t)n;
    if (payload != NULL) {
        for (uint16_t k = 0; k < n; k++) out[i++] = payload[k];
    }
    return proto_append_checksum(out, i);
}

uint16_t proto_pack_uplink_v1(uint8_t *out, uint8_t func,
                              const uint8_t *payload, uint16_t n)
{
    if (out == NULL || n > PROTO_DL_MAX_DATA) return 0;

    uint16_t i = 0;
    out[i++] = PROTO_UPLINK_MAGIC_V1;
    out[i++] = func;
    out[i++] = (uint8_t)n;
    if (payload != NULL) {
        for (uint16_t k = 0; k < n; k++) out[i++] = payload[k];
    }
    return proto_append_checksum(out, i);
}
