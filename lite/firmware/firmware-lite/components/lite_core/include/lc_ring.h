#ifndef LC_RING_H
#define LC_RING_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 单生产者单消费者环形缓冲（音频上下行各一个），放在 PSRAM */
typedef struct {
    uint8_t *buf;
    size_t   cap;
    size_t   head;   /* 写 */
    size_t   tail;   /* 读 */
    uint32_t overruns;
} lc_ring_t;

static inline void lc_ring_init(lc_ring_t *r, uint8_t *buf, size_t cap)
{
    r->buf = buf; r->cap = cap; r->head = 0; r->tail = 0; r->overruns = 0;
}

static inline size_t lc_ring_used(const lc_ring_t *r)
{
    return (r->head + r->cap - r->tail) % r->cap;
}

static inline size_t lc_ring_free(const lc_ring_t *r)
{
    return (r->cap - 1) - lc_ring_used(r);
}

static inline size_t lc_ring_write(lc_ring_t *r, const void *src, size_t n)
{
    const uint8_t *p = (const uint8_t *)src;
    size_t space = lc_ring_free(r);
    size_t i;
    if (n > space) { r->overruns++; n = space; }
    for (i = 0; i < n; i++) {
        r->buf[r->head] = p[i];
        r->head = (r->head + 1) % r->cap;
    }
    return n;
}

static inline size_t lc_ring_read(lc_ring_t *r, void *dst, size_t n)
{
    uint8_t *p = (uint8_t *)dst;
    size_t have = lc_ring_used(r);
    size_t i;
    if (n > have) n = have;
    for (i = 0; i < n; i++) {
        p[i] = r->buf[r->tail];
        r->tail = (r->tail + 1) % r->cap;
    }
    return n;
}

#endif
