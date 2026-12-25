#ifndef DART_GUIDE_WIRE_H
#define DART_GUIDE_WIRE_H
#include "guidance.h"
#include "protocol.h"

/* 丢目标只释放导引，保留 F103 滚转。正常跟踪仍传两个 int16，包括 (0,0)。 */
static inline int guide_send(const guide_state *g,
                             int (*send)(uint8_t, const void *, unsigned))
{
    if (!g->active) return 0;
    if (g->release) return send(DART_GUIDE_RELEASE, NULL, 0);
    uint8_t payload[4];
    for (unsigned i=0; i<2; ++i) {
        uint16_t v = (uint16_t)g->w10[i];
        payload[2*i] = (uint8_t)v;
        payload[2*i+1] = (uint8_t)(v >> 8);
    }
    return send(DART_GUIDE, payload, sizeof(payload));
}
#endif
