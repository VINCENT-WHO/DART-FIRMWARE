/* 飞行静默写卡两段式环形缓冲（D2RAM + AXIRAM）与静默门控回归测试。 */
#include "flight_spool.h"
#include "guidance.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static void test_two_segment_ring(void)
{
    uint8_t s0[100], s1[60];
    dart_spool sp;
    dart_spool_init(&sp, s0, sizeof(s0), s1, sizeof(s1));
    assert(sp.total_cap == 160u && dart_spool_used(&sp) == 0u && dart_spool_free(&sp) == 160u);

    uint8_t expected[4096], actual[4096];
    uint32_t wpos = 0, rpos = 0;
    uint32_t rng = 0x12345678u;
    for (unsigned step = 0; step < 300u; ++step) {
        rng = rng * 1664525u + 1013904223u;
        uint32_t wlen = (rng % 47u) + 1u;
        if (wpos + wlen <= sizeof(expected) && dart_spool_free(&sp) >= wlen) {
            for (uint32_t i = 0; i < wlen; ++i) expected[wpos + i] = (uint8_t)((wpos + i) * 37u + 11u);
            assert(dart_spool_push(&sp, expected + wpos, wlen) == 1);
            wpos += wlen;
        } else if (wpos + wlen <= sizeof(expected)) {
            /* 满缓冲拒绝写入，且不能破坏既有数据。 */
            uint32_t before = dart_spool_used(&sp);
            assert(dart_spool_push(&sp, expected, wlen) == 0);
            assert(dart_spool_used(&sp) == before);
        }
        if ((step & 1u) == 0u && dart_spool_used(&sp) > 0u) {
            const uint8_t *ptr = NULL;
            uint32_t n = dart_spool_peek(&sp, &ptr, (rng % 53u) + 1u);
            assert(n > 0u && ptr != NULL);
            memcpy(actual + rpos, ptr, n);
            dart_spool_consume(&sp, n);
            rpos += n;
        }
    }
    while (dart_spool_used(&sp) > 0u) {
        const uint8_t *ptr = NULL;
        uint32_t n = dart_spool_peek(&sp, &ptr, 32u);
        assert(n > 0u && ptr != NULL);
        memcpy(actual + rpos, ptr, n);
        dart_spool_consume(&sp, n);
        rpos += n;
    }
    assert(rpos == wpos && rpos > 1500u);
    assert(memcmp(expected, actual, rpos) == 0);
    assert(dart_spool_peak(&sp) <= 160u && dart_spool_peak(&sp) >= 120u);
}

static void test_flight_quiet_window_and_sd_stall(void)
{
    /* 1) 静默门控仅在自动触发的 RECORDING 会话前 GUIDE_SD_QUIET_US 生效，支持 uint32 回绕。 */
    uint32_t start = UINT32_MAX - 500000u;
    assert(guide_sd_quiet_active(1, 1, 1, start, start) == 1);
    assert(guide_sd_quiet_active(1, 1, 1, start + GUIDE_SD_QUIET_US - 1u, start) == 1);
    assert(guide_sd_quiet_active(1, 1, 1, start + GUIDE_SD_QUIET_US, start) == 0);
    assert(guide_sd_quiet_active(0, 1, 1, start + 1000u, start) == 0); /* 手动录像不静默 */
    assert(guide_sd_quiet_active(1, 0, 1, start + 1000u, start) == 0); /* 未触发不静默 */
    assert(guide_sd_quiet_active(1, 1, 0, start + 1000u, start) == 0); /* 非录像态不静默 */

    /* 2) 模拟真实生产容量（D2 80 KB + AXI 48 KB = 128 KB）：
     *    - [-0.20, +1.90 s] 写入 2100 条 IMU(48 B) + 95 条 Roll(62 B) + 60 条 Guide(44 B) = ~109 KB，
     *      全程零 SD 写入且剩余 > 18 KB 余量；
     *    - 1.90 s 静默结束后，首块 8 KB 刷盘遭遇 REC00084 同款 519 ms SD GC 卡顿，
     *      卡顿期间新到 519 条 IMU(~25 KB) 被立刻排入环形缓冲，零溢出且字节流完全保序。 */
    static uint8_t d2[81920], axi[49152];
    dart_spool sp;
    dart_spool_init(&sp, d2, sizeof(d2), axi, sizeof(axi));
    uint8_t pkt[64];
    uint32_t total_written = 0, total_flushed = 0;

    /* 触发前 200 ms + 飞行静默 1900 ms = 2100 ms，全程零刷盘。 */
    for (unsigned ms = 0; ms < 2100u; ++ms) {
        memset(pkt, (int)(ms & 0xFFu), 48u);
        assert(dart_spool_push(&sp, pkt, 48u) == 1);
        total_written += 48u;
        if (ms >= 200u && (ms % 20u) == 0u) {
            assert(dart_spool_push(&sp, pkt, 62u) == 1);
            total_written += 62u;
        }
        if (ms >= 900u && (ms % 20u) == 0u) {
            assert(dart_spool_push(&sp, pkt, 44u) == 1);
            total_written += 44u;
        }
    }
    assert(dart_spool_used(&sp) == total_written);
    assert(dart_spool_free(&sp) > 18000u); /* 1.90 s 末仍有充足缓冲余量 */

    /* 1.90 s 起：首块 8 KB 写盘卡住 519 ms，随后立即排空 519 ms 新到达 IMU(48 B * 519 = 24912 B)。 */
    const uint8_t *ptr = NULL;
    uint32_t n = dart_spool_peek(&sp, &ptr, 8192u);
    assert(n == 8192u);
    dart_spool_consume(&sp, n);
    total_flushed += n;
    for (unsigned ms = 0; ms < 519u; ++ms) {
        assert(dart_spool_push(&sp, pkt, 48u) == 1);
        total_written += 48u;
    }
    /* 后续按 8 KB 分块全部排空 */
    while (dart_spool_used(&sp) > 0u) {
        n = dart_spool_peek(&sp, &ptr, 8192u);
        assert(n > 0u);
        dart_spool_consume(&sp, n);
        total_flushed += n;
    }
    assert(total_flushed == total_written);
}

static void test_video_spool_frames(void)
{
    typedef struct { uint32_t time_us, size, cam_frames; } hdr_t;
    static uint8_t axi[53248], dtcm[28672];
    dart_spool vsp;
    dart_spool_init(&vsp, axi, sizeof(axi), dtcm, sizeof(dtcm));
    assert(vsp.total_cap == 81920u);

    /* 模拟 0~1.90 s 缓存 38 帧（每帧 2100 B + 12 B 头 = 80256 B，横跨 AXI 与 DTCM 两段） */
    uint8_t jpeg[2100];
    for (unsigned i = 0; i < 38u; ++i) {
        hdr_t h = { .time_us = i * 40000u, .size = sizeof(jpeg), .cam_frames = i * 2u + 1u };
        memset(jpeg, (int)(i + 1u), sizeof(jpeg));
        assert(dart_spool_push(&vsp, &h, (uint32_t)sizeof(h)) == 1);
        assert(dart_spool_push(&vsp, jpeg, (uint32_t)sizeof(jpeg)) == 1);
    }
    /* 1.90 s 后逐帧弹出，必须严格保序且字节完全一致。 */
    uint8_t out[2100];
    for (unsigned i = 0; i < 38u; ++i) {
        hdr_t h = {0};
        assert(dart_spool_pop(&vsp, &h, (uint32_t)sizeof(h)) == 1);
        assert(h.time_us == i * 40000u && h.size == sizeof(jpeg) && h.cam_frames == i * 2u + 1u);
        assert(dart_spool_pop(&vsp, out, h.size) == 1);
        for (unsigned k = 0; k < sizeof(out); ++k) assert(out[k] == (uint8_t)(i + 1u));
    }
    assert(dart_spool_used(&vsp) == 0u);
}

int main(void)
{
    test_two_segment_ring();
    test_flight_quiet_window_and_sd_stall();
    test_video_spool_frames();
    puts("PASS: two-segment flight spool wrap/integrity, quiet window gate, video spool, and 519ms SD GC resilience");
    return 0;
}
