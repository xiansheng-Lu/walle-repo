/**
 * @file proto.c
 * @brief 协议编解码实现。所有多字节字段显式小端，不依赖结构体对齐。
 */
#include "proto.h"
#include <string.h>

/* ---------------- 小工具 ---------------- */
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF); p[3] = (uint8_t)((v >> 24) & 0xFF);
}

uint16_t proto_crc16(const uint8_t *p, size_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

size_t proto_encode(uint8_t type, uint16_t seq, const void *payload, uint16_t len,
                    uint8_t *out, size_t cap) {
    size_t total = (size_t)PROTO_HDR_LEN + len + 2;
    if (len > PROTO_MAX_PAYLOAD || cap < total) return 0;
    out[0] = PROTO_SOF0; out[1] = PROTO_SOF1;
    out[2] = WALLE_PROTO_VER; out[3] = type;
    wr16(out + 4, seq);
    wr16(out + 6, len);
    if (len && payload) memcpy(out + PROTO_HDR_LEN, payload, len);
    wr16(out + PROTO_HDR_LEN + len, proto_crc16(out + 2, (size_t)6 + len));
    return total;
}

/* ---------------- 解码 ---------------- */
void proto_dec_init(proto_dec_t *d) { memset(d, 0, sizeof(*d)); }

static int seq_accept(proto_dec_t *d, uint16_t seq) {
    if (!d->seq_init) { d->last_seq = seq; d->seq_init = 1; return 1; }
    int16_t diff = (int16_t)(seq - d->last_seq);   /* 回绕安全 */
    if (diff <= 0) { d->stat_seq++; return 0; }    /* 重复或回退 → 丢弃 */
    d->last_seq = seq;
    return 1;
}

int proto_dec_feed(proto_dec_t *d, const uint8_t *data, size_t n,
                   frame_t *out, int max_out) {
    int cnt = 0;

    if (n > sizeof(d->buf) - d->n) {                /* 缓冲区爆掉：丢旧保新 */
        d->stat_dropped += (uint32_t)d->n;
        d->n = 0;
    }
    if (n > sizeof(d->buf)) {
        d->stat_dropped += (uint32_t)(n - sizeof(d->buf));
        data += n - sizeof(d->buf);
        n = sizeof(d->buf);
    }
    memcpy(d->buf + d->n, data, n);
    d->n = (uint16_t)(d->n + n);

    for (;;) {
        uint16_t i = 0;
        while (i + 1u < d->n && !(d->buf[i] == PROTO_SOF0 && d->buf[i + 1] == PROTO_SOF1)) i++;
        if (i + 1u >= d->n) {
            if (d->n > 1) {                          /* 保留最后 1 字节，防 SOF 被切断 */
                d->stat_dropped += (uint32_t)(d->n - 1);
                d->buf[0] = d->buf[d->n - 1];
                d->n = 1;
            }
            break;
        }
        if (i) {
            d->stat_dropped += i;
            memmove(d->buf, d->buf + i, (size_t)(d->n - i));
            d->n = (uint16_t)(d->n - i);
        }
        if (d->n < PROTO_HDR_LEN) break;

        uint8_t  type = d->buf[3];
        uint16_t seq  = rd16(d->buf + 4);
        uint16_t len  = rd16(d->buf + 6);
        if (len > PROTO_MAX_PAYLOAD) { d->stat_len_err++; memmove(d->buf, d->buf + 2, (size_t)(d->n - 2)); d->n -= 2; continue; }
        uint16_t total = (uint16_t)(PROTO_HDR_LEN + len + 2);
        if (d->n < total) break;

        uint16_t crc = rd16(d->buf + PROTO_HDR_LEN + len);
        if (crc != proto_crc16(d->buf + 2, (size_t)6 + len)) {
            d->stat_crc_err++;
            d->crc_burst++;
            memmove(d->buf, d->buf + 2, (size_t)(d->n - 2));
            d->n -= 2;
            continue;
        }
        d->crc_burst = 0;

        if (d->buf[2] != WALLE_PROTO_VER) d->stat_bad_ver++;
        else if (!seq_accept(d, seq)) { /* 丢弃重复/回退 */ }
        else if (cnt < max_out) {
            out[cnt].type = type;
            out[cnt].seq  = seq;
            out[cnt].len  = len;
            if (len) memcpy(out[cnt].payload, d->buf + PROTO_HDR_LEN, len);
            cnt++;
            d->stat_ok++;
        } else {
            d->stat_dropped++;
        }
        memmove(d->buf, d->buf + total, (size_t)(d->n - total));
        d->n = (uint16_t)(d->n - total);
    }
    return cnt;
}

/* ---------------- 载荷解析 ---------------- */
int proto_parse_motion(const frame_t *f, mscript_t *out) {
    const uint8_t *p = f->payload;
    if (f->len < 14) return -1;
    memset(out, 0, sizeof(*out));
    out->n_seg        = p[0];
    out->flags        = p[1];
    out->priority     = p[2];
    out->t_ref        = p[3];
    out->ref_stream   = rd16(p + 4);
    out->hash         = rd32(p + 6);
    out->transition_ms= rd16(p + 10);
    out->counter      = rd16(p + 12);
    if (out->n_seg > SEG_MAX_N) return -2;
    uint16_t off = 14;
    if (out->flags & 0x08) {
        if (f->len < off + 20) return -1;
        for (int i = 0; i < 10; i++) out->pose[i] = (int16_t)rd16(p + off + i * 2);
        out->has_pose = 1;
        off = (uint16_t)(off + 20);
    }
    if (f->len < off + (uint16_t)out->n_seg * 10u) return -1;
    for (int i = 0; i < out->n_seg; i++) {
        const uint8_t *s = p + off + i * 10;
        out->seg[i].joint_id = s[0];
        out->seg[i].seg_flags= s[1];
        out->seg[i].to       = (int16_t)rd16(s + 2);
        out->seg[i].t_start  = rd16(s + 4);
        out->seg[i].dur      = rd16(s + 6);
        out->seg[i].easing   = s[8];
    }
    return 0;
}

int proto_parse_move(const frame_t *f, move_t *out) {
    if (f->len < 7) return -1;
    out->kind       = f->payload[0];
    out->speed_pct  = f->payload[1];
    out->amount     = (int16_t)rd16(f->payload + 2);
    out->timeout_ms = rd16(f->payload + 4);
    out->flags      = f->payload[6];
    return 0;
}

int proto_parse_twist(const frame_t *f, twist_t *out) {
    if (f->len < 6) return -1;
    out->v_l    = (int16_t)rd16(f->payload);
    out->v_r    = (int16_t)rd16(f->payload + 2);
    out->ttl_ms = rd16(f->payload + 4);
    return 0;
}

int proto_parse_arm(const frame_t *f, arm_t *out) {
    if (f->len < 2) return -1;
    out->magic = f->payload[0];
    out->flags = f->payload[1];
    return (out->magic == 0xA5) ? 0 : -2;
}

int proto_parse_hb(const frame_t *f, uint8_t *flags, uint8_t *degrade, uint16_t *ttl) {
    if (f->len < 4) return -1;
    *flags   = f->payload[0];
    *degrade = f->payload[1];
    *ttl     = rd16(f->payload + 2);
    return 0;
}

/* ---------------- STATE ---------------- */
size_t proto_pack_state(const state_t *s, uint8_t *out, size_t cap) {
    if (cap < PROTO_STATE_LEN) return 0;
    memset(out, 0, PROTO_STATE_LEN);
    wr32(out + 0, s->ts_us);
    wr16(out + 4, s->vbat_mv);
    out[6] = s->soc;
    out[7] = s->flags;
    wr16(out + 8, (uint16_t)s->ibat_ma);
    for (int i = 0; i < WALLE_NJ; i++) wr16(out + 10 + i * 2, (uint16_t)s->joint[i]);
    for (int i = 0; i < 2; i++) wr16(out + 26 + i * 2, (uint16_t)s->rpm[i]);
    for (int i = 0; i < 2; i++) wr16(out + 30 + i * 2, (uint16_t)s->ma[i]);
    for (int i = 0; i < 2; i++) wr16(out + 34 + i * 2, s->tof[i]);
    wr16(out + 38, s->tof_rear);
    out[40] = s->ir_mask;            /* I2 v1.2 */
    out[41] = s->filler_ver;
    out[42] = s->table_preset;
    out[43] = s->tof_min_mm;
    out[44] = s->tof_ref_mm;
    out[45] = s->fwd_burst;
    /* 46..47 = rsvd，memset 已置 0 */
    for (int i = 0; i < 6; i++) wr16(out + 48 + i * 2, (uint16_t)s->imu[i]);
    out[60] = s->state;
    out[61] = s->degrade;
    wr16(out + 62, s->fault_flags);
    out[64] = s->fault_count;
    return PROTO_STATE_LEN;
}

int proto_parse_state(const uint8_t *p, uint16_t len, state_t *out) {
    uint32_t crc;
    if (len != PROTO_STATE_LEN) return -1;
    crc = proto_crc16(p, len); (void)crc;   /* 载荷本身不带 CRC，保留调用以便将来扩展 */
    out->ts_us   = rd32(p + 0);
    out->vbat_mv = rd16(p + 4);
    out->soc     = p[6];
    out->flags   = p[7];
    out->ibat_ma = (int16_t)rd16(p + 8);
    for (int i = 0; i < WALLE_NJ; i++) out->joint[i] = (int16_t)rd16(p + 10 + i * 2);
    for (int i = 0; i < 2; i++) out->rpm[i] = (int16_t)rd16(p + 26 + i * 2);
    for (int i = 0; i < 2; i++) out->ma[i]  = (int16_t)rd16(p + 30 + i * 2);
    for (int i = 0; i < 2; i++) out->tof[i] = rd16(p + 34 + i * 2);
    out->tof_rear = rd16(p + 38);
    out->ir_mask       = p[40];      /* I2 v1.2 */
    out->filler_ver    = p[41];
    out->table_preset  = p[42];
    out->tof_min_mm    = p[43];
    out->tof_ref_mm    = p[44];
    out->fwd_burst     = p[45];
    for (int i = 0; i < 2; i++) out->rsvd[i] = p[46 + i];
    for (int i = 0; i < 6; i++) out->imu[i]  = (int16_t)rd16(p + 48 + i * 2);
    out->state       = p[60];
    out->degrade     = p[61];
    out->fault_flags = rd16(p + 62);
    out->fault_count = p[64];
    return 0;
}

/* ---------------- 其它上行 ---------------- */
size_t proto_pack_event(uint8_t code, uint8_t arg, uint32_t ts_us,
                        const char *detail, uint8_t *out, size_t cap) {
    uint16_t dl = 0;
    if (detail) { size_t l = strlen(detail); dl = (uint16_t)(l > 64 ? 64 : l); }
    if (cap < (size_t)8 + dl) return 0;
    out[0] = code; out[1] = arg;
    wr32(out + 2, ts_us);
    wr16(out + 6, dl);
    if (dl) memcpy(out + 8, detail, dl);
    return (size_t)8 + dl;
}

size_t proto_pack_fault(uint16_t code, uint16_t arg, uint8_t sev, uint32_t ts_us,
                        uint8_t *out, size_t cap) {
    if (cap < 10) return 0;
    wr16(out + 0, code); wr16(out + 2, arg);
    out[4] = sev; out[5] = 0;
    wr32(out + 6, ts_us);
    return 10;
}

size_t proto_pack_ack(uint8_t acked_type, uint16_t acked_seq, uint8_t status,
                      uint8_t *out, size_t cap) {
    if (cap < 4) return 0;
    out[0] = acked_type; wr16(out + 1, acked_seq); out[3] = status;
    return 4;
}

size_t proto_pack_timesync(uint32_t t0, uint32_t t1, uint16_t proc_us,
                           uint8_t *out, size_t cap) {
    if (cap < 10) return 0;
    wr32(out + 0, t0); wr32(out + 4, t1); wr16(out + 8, proc_us);
    return 10;
}

size_t proto_pack_cmd_word(uint8_t id, uint8_t conf_pct, uint8_t *out, size_t cap) {
    if (cap < 4) return 0;
    out[0] = id; out[1] = conf_pct; wr16(out + 2, 0);
    return 4;
}

/* ---------------- I2 v1.1 新增载荷 ---------------- */

int proto_parse_preset(const frame_t *f, preset_t *out) {
    if (!f || !out || f->type != PT_TABLE_PRESET || f->len < 6) return -1;
    out->preset_id        = f->payload[0];
    out->timing_budget_ms = f->payload[1];
    out->roi              = f->payload[2];
    out->edge_rise_mm     = f->payload[3];   /* I1 v1.2：edge_rise_mm（原 edge_jump_mm） */
    out->vmax_mmps        = f->payload[4];
    out->flags            = f->payload[5];
    return 0;
}

size_t proto_pack_preset_up(uint8_t preset_id, uint8_t ground_mask, uint8_t tof_signal_rate,
                            uint8_t *out, size_t cap) {
    if (cap < 4) return 0;
    out[0] = preset_id;
    out[1] = ground_mask;
    out[2] = tof_signal_rate;
    out[3] = 0;
    return 4;
}

int proto_parse_say(const frame_t *f, say_t *out) {
    if (!f || !out || f->type != PT_SAY_LOCAL) return -1;
    if (f->len < 2) return -1;
    out->sound_id = f->payload[0];
    out->gain_pct = f->payload[1];
    out->act      = (f->len >= 3) ? f->payload[2] : SAY_ACT_PLAY;
    out->lib_id   = (f->len >= 4) ? f->payload[3] : 0;
    out->lib_ver  = (f->len >= 5) ? f->payload[4] : 0;
    return 0;
}
