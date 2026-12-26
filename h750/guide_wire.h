#ifndef DART_GUIDE_WIRE_H
#define DART_GUIDE_WIRE_H
#include "guidance.h"
#include "protocol.h"

/* 丢目标只释放导引，保留 F103 滚转。
 * - 方案 A（use_pn=1）：发 DART_GUIDE_PN，载荷 [pitch_w10(0.1°/s), yaw_ay_mmps2(mm/s²,右正)]；
 * - 追踪回退（use_pn=0）：发 DART_GUIDE，载荷 [pitch_w10, yaw_w10]。 */
static inline int guide_send(const guide_state *g,
                             int (*send)(uint8_t, const void *, unsigned))
{
    if (!g->active) return 0;
    if (g->release) return send(DART_GUIDE_RELEASE, NULL, 0);
    uint8_t payload[4];
    uint16_t v0 = (uint16_t)g->w10[0];
    uint16_t v1 = (uint16_t)(g->use_pn ? g->ay_cmd_mmps2 : g->w10[1]);
    payload[0] = (uint8_t)v0;
    payload[1] = (uint8_t)(v0 >> 8);
    payload[2] = (uint8_t)v1;
    payload[3] = (uint8_t)(v1 >> 8);
    return send(g->use_pn ? DART_GUIDE_PN : DART_GUIDE, payload, sizeof(payload));
}
#endif
