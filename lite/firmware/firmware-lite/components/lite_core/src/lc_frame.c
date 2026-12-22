#include "lc_frame.h"

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t get_u32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

int lc_frame_encode(uint8_t out[LC_FRAME_HDR_LEN], const lc_frame_hdr_t *h)
{
    if (out == 0 || h == 0) return -1;
    out[0] = h->version ? h->version : LC_FRAME_VERSION;
    out[1] = h->type;
    put_u16(&out[2], h->reserved);
    put_u32(&out[4], h->payload_len);
    put_u32(&out[8], h->timestamp);
    put_u32(&out[12], h->seq);
    return LC_FRAME_HDR_LEN;
}

int lc_frame_decode(const uint8_t in[LC_FRAME_HDR_LEN], lc_frame_hdr_t *h)
{
    if (in == 0 || h == 0) return -1;
    if (in[0] != LC_FRAME_VERSION) return -2;
    h->version     = in[0];
    h->type        = in[1];
    h->reserved    = get_u16(&in[2]);
    h->payload_len = get_u32(&in[4]);
    h->timestamp   = get_u32(&in[8]);
    h->seq         = get_u32(&in[12]);
    if (h->payload_len > 4096) return -3;   /* 本机上限，防越界 */
    return 0;
}
