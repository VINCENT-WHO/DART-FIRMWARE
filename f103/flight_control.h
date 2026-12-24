#ifndef DART_F103_FLIGHT_CONTROL_H
#define DART_F103_FLIGHT_CONTROL_H
#include "control_mode.h"
#include "auto_record.h"

typedef struct {
    dart_trigger trigger;
    volatile unsigned launched;
    uint32_t launch_us;
    f103_roll_state roll;
    int32_t offset[4];              /* 实际写入中立点的偏置 */
    volatile unsigned guiding;
    /* 主循环关中断写，TIM3 读。 */
    volatile int16_t w10[2];
    volatile unsigned have_guide, neutral_requested;
    volatile uint32_t guide_us;
} f103_flight;

/* 只有自动就绪窗口可以触发。由采样中断写入，滚转开关不影响判定。
 * 锁存位随之后的 IMU 样本一并发送，首个触发包丢失时可在下一包恢复。 */
static inline void f103_launch_step(f103_flight *f, unsigned ready, dart_imu *s)
{
    s->flags = (s->flags & ~IMU_TRIGGERED) | IMU_TRIGGER_SOURCE;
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

/* 无论保存成败，离开就绪/录像窗口都撤销本轮控制权限。 */
static inline void f103_flight_reset(f103_flight *f)
{
    *f = (f103_flight){0};
}

static inline int f103_flight_window(unsigned led)
{
    return led == DART_LED_ARMED || led == DART_LED_RECORDING;
}

static inline void f103_recorder_change(f103_flight *f, unsigned previous, unsigned next)
{
    /* 处理同一个采样周期内连续收到的结束、准备、重新就绪心跳。 */
    if (!f103_flight_window(next) ||
        (next == DART_LED_ARMED && previous != DART_LED_ARMED))
        f103_flight_reset(f);
}

static inline void f103_receive_guide(f103_flight *f, int16_t pitch, int16_t yaw, uint32_t now)
{
    if (!f->launched) return;
    f->neutral_requested = 0;
    f->w10[0] = pitch;
    f->w10[1] = yaw;
    f->guide_us = now;
    f->have_guide = 1;
}

/* 调用者在临界区内交付完整包。异常长度不能续期。 */
static inline void f103_guide_packet(f103_flight *f, const dart_packet *p, uint32_t now)
{
    if (!f->launched) return;
    if (p->type == DART_GUIDE_NEUTRAL && p->length == 0) {
        f103_receive_guide(f, 0, 0, now);
        f->neutral_requested = 1;
    } else if (p->type == DART_GUIDE && p->length == 4) {
        int16_t pitch = (int16_t)(p->data[0] | (uint16_t)p->data[1] << 8);
        int16_t yaw = (int16_t)(p->data[2] | (uint16_t)p->data[3] << 8);
        f103_receive_guide(f, pitch, yaw, now);
    }
}

static inline void f103_neutral(f103_flight *f)
{
    f->guiding = 0;
    memset(f->offset, 0, sizeof(f->offset));
    memset(&f->roll, 0, sizeof(f->roll));
}

/* 采样有效性在触发和两条反馈路径之前统一判定。FRESH 只表示有新值。 */
static inline void f103_flight_step(f103_flight *f, unsigned led, dart_imu *s)
{
    if (!f103_flight_window(led)) {
        f103_flight_reset(f);
        s->flags = (s->flags & ~IMU_TRIGGERED) | IMU_TRIGGER_SOURCE;
        return;
    }
    unsigned valid = dart_imu_control_valid(s);
    f103_launch_step(f, valid && led == DART_LED_ARMED, s);
    if (!valid || !f->launched) {
        f103_neutral(f);
        return;
    }
#if F103_GUIDE_ENABLE
    if (f->have_guide && (uint32_t)(s->time_us - f->guide_us) >= F103_GUIDE_TIMEOUT_US)
        f->have_guide = f->neutral_requested = 0;
    if (led == DART_LED_RECORDING && f->have_guide) {
        if (f->neutral_requested) {
            f103_neutral(f);
            return;
        }
        int32_t ep = (f->w10[0] - f103_gyro_raw_to_dps10(s->gyro[1])) * F103_GUIDE_SIGN_PITCH;
        int32_t ey = (f->w10[1] - f103_gyro_raw_to_dps10(s->gyro[2])) * F103_GUIDE_SIGN_YAW;
        if (!f->guiding) memset(f->offset, 0, sizeof(f->offset));
        f103_guide_alloc_step(ep, ey, F103_GUIDE_V10,
                              F103_GUIDE_KW_PITCH_Q4, F103_GUIDE_KW_YAW_Q4,
                              F103_GUIDE_MAX_US, F103_GUIDE_SLEW_US, f->offset);
        f->guiding = 1;
        return;
    }
#endif
    f->guiding = 0;
    int32_t u = 0;
#if F103_ROLL_ENABLE
    u = f103_roll_step(&f->roll, f103_gyro_raw_to_dps10(s->gyro[0]),
                       (s->time_us - f->launch_us) / 1000u,
                       F103_ROLL_KP_Q4, F103_ROLL_KD_Q8, F103_ROLL_KI_Q8,
                       F103_ROLL_LIMIT_US, F103_ROLL_SIGN);
#endif
    for (unsigned i = 0; i < 4; ++i) f->offset[i] = u;
}
#endif
