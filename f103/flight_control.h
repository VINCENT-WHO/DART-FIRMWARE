#ifndef DART_F103_FLIGHT_CONTROL_H
#define DART_F103_FLIGHT_CONTROL_H
#include "control_mode.h"
#include "auto_record.h"

typedef struct {
    dart_trigger trigger;
    unsigned launched;
    uint32_t launch_us;
} f103_flight;

/* 只有自动就绪窗口可以触发。由采样中断写入，滚转开关不影响判定。
 * 锁存位随之后的 IMU 样本一并发送，首个触发包丢失时可在下一包恢复。 */
static inline void f103_launch_step(f103_flight *f, unsigned ready, dart_imu *s)
{
    s->flags |= IMU_TRIGGER_SOURCE;
    if (!f->launched) {
        if (!ready) {
            f->trigger = (dart_trigger){0};
        } else if (dart_trigger_update(&f->trigger, s)) {
            f->launched = 1;
            f->launch_us = s->time_us;
        }
    }
    if (f->launched) s->flags |= IMU_TRIGGERED;
}
#endif
