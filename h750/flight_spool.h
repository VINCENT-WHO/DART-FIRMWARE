#ifndef DART_FLIGHT_SPOOL_H
#define DART_FLIGHT_SPOOL_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* 两段式环形字节缓冲（如 D2RAM 80 KB + AXIRAM 48 KB = 128 KB）：
 *   - 自动飞行静默窗口（0~1.90 s）内仅做纯 RAM 追加，零 SD 写盘阻塞，彻底消除 TF 卡 GC 尖峰对导引的影响；
 *   - 静默窗口结束后按 8 KB 分块顺序出队刷盘，严格保持字节流时间顺序，每次出队后立即排空串口 IMU 队列。
 * 同样支持单段模式（seg1=NULL, cap1=0），用于缓冲飞行期 DETECT.CSV 文本行。 */
typedef struct {
    uint8_t *seg[2];
    uint32_t cap[2];
    uint32_t total_cap;
    uint32_t head;
    uint32_t used;
    uint32_t peak;
} dart_spool;

static inline void dart_spool_init(dart_spool *s, uint8_t *seg0, uint32_t cap0,
                                   uint8_t *seg1, uint32_t cap1)
{
    s->seg[0] = seg0;
    s->cap[0] = seg0 ? cap0 : 0u;
    s->seg[1] = seg1;
    s->cap[1] = seg1 ? cap1 : 0u;
    s->total_cap = s->cap[0] + s->cap[1];
    s->head = 0u;
    s->used = 0u;
    s->peak = 0u;
}

static inline void dart_spool_reset(dart_spool *s)
{
    s->head = 0u;
    s->used = 0u;
    s->peak = 0u;
}

static inline uint32_t dart_spool_used(const dart_spool *s) { return s->used; }
static inline uint32_t dart_spool_free(const dart_spool *s) { return s->total_cap - s->used; }
static inline uint32_t dart_spool_peak(const dart_spool *s) { return s->peak; }

/* 追加完整块；空间不足时返回 0 且不修改已有数据。 */
static inline int dart_spool_push(dart_spool *s, const void *data, uint32_t n)
{
    if (!n) return 1;
    if (n > s->total_cap - s->used) return 0;
    const uint8_t *src = (const uint8_t *)data;
    uint32_t pos = s->head + s->used;
    if (pos >= s->total_cap) pos -= s->total_cap;
    uint32_t rem = n;
    while (rem > 0u) {
        unsigned idx = (pos < s->cap[0]) ? 0u : 1u;
        uint32_t off = idx ? (pos - s->cap[0]) : pos;
        uint32_t room = s->cap[idx] - off;
        uint32_t chunk = rem < room ? rem : room;
        memcpy(s->seg[idx] + off, src, chunk);
        src += chunk;
        rem -= chunk;
        pos += chunk;
        if (pos >= s->total_cap) pos -= s->total_cap;
    }
    s->used += n;
    if (s->used > s->peak) s->peak = s->used;
    return 1;
}

/* 返回从 head 起连续可读的一段指针及长度（不超过 max_len，且不跨段/不回绕）。 */
static inline uint32_t dart_spool_peek(const dart_spool *s, const uint8_t **ptr, uint32_t max_len)
{
    if (!s->used || !max_len) {
        if (ptr) *ptr = NULL;
        return 0u;
    }
    unsigned idx = (s->head < s->cap[0]) ? 0u : 1u;
    uint32_t off = idx ? (s->head - s->cap[0]) : s->head;
    uint32_t avail = s->cap[idx] - off;
    if (avail > s->used) avail = s->used;
    if (avail > max_len) avail = max_len;
    if (ptr) *ptr = s->seg[idx] + off;
    return avail;
}

static inline void dart_spool_consume(dart_spool *s, uint32_t n)
{
    if (n > s->used) n = s->used;
    s->head += n;
    if (s->head >= s->total_cap) s->head -= s->total_cap;
    s->used -= n;
    if (!s->used) s->head = 0u;
}

/* 连续读取并弹出 n 字节（支持跨两段与回绕）；可用字节不足时返回 0 且不修改状态。 */
static inline int dart_spool_pop(dart_spool *s, void *dst, uint32_t n)
{
    if (!n) return 1;
    if (n > s->used) return 0;
    uint8_t *out = (uint8_t *)dst;
    uint32_t rem = n;
    while (rem > 0u) {
        const uint8_t *ptr = NULL;
        uint32_t chunk = dart_spool_peek(s, &ptr, rem);
        if (!chunk) return 0;
        memcpy(out, ptr, chunk);
        out += chunk;
        rem -= chunk;
        dart_spool_consume(s, chunk);
    }
    return 1;
}

#endif
