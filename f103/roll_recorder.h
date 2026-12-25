#ifndef DART_F103_ROLL_RECORDER_H
#define DART_F103_ROLL_RECORDER_H
#include "flight_control.h"
#include "roll_log.h"

typedef struct {
    dart_roll_log pending;
    uint32_t previous_us;
    uint16_t phase_after;
    unsigned primed;
} f103_roll_recorder;

static inline unsigned f103_roll_mode(const f103_flight *f, const dart_imu *s)
{
    if (!dart_imu_control_valid(s)) return ROLL_MODE_INVALID;
    if (f->guiding) return ROLL_MODE_GUIDE;
    if (f->roll_transition) return f->neutral_requested ? ROLL_MODE_CENTER : ROLL_MODE_HANDOVER;
    return F103_ROLL_ENABLE ? ROLL_MODE_ACTIVE : ROLL_MODE_OFF;
}

/* TIM2 在计数回绕时统一装载 CCR。采样中断是正常模式的唯一写入者。
 * 若回绕发生在本次四路写入之间，硬件可能装载了混合值，标记本帧不可用。 */
static inline int f103_roll_record(f103_roll_recorder *r, const f103_flight *f,
                                   const dart_imu *s, const uint16_t pwm_us[4],
                                   uint32_t now_us, uint16_t before, uint16_t after,
                                   dart_roll_log *out)
{
    if (!f->launched) {
        r->primed = 0;
        return 0;
    }
    unsigned during_write = after < before;
    unsigned missed = now_us - r->previous_us >= DART_PWM_PERIOD_US;
    int emit = r->primed && (before < r->phase_after || during_write || missed);
    if (emit) {
        *out = r->pending;
        out->pwm_start_us = now_us - before + (during_write ? DART_PWM_PERIOD_US : 0u);
        if (during_write || missed) out->status |= ROLL_LOG_UNCERTAIN;
    }
    r->primed = 1;
    r->previous_us = now_us;
    r->phase_after = after;
    r->pending = (dart_roll_log){
        .sequence=s->sequence, .sample_us=s->time_us, .launch_us=f->launch_us,
        .angle_udeg=f->roll_est.angle_udeg, .rate_dps10=f->roll.lp, .acc_dps2_10=f->roll.acc,
        .bias_raw=f->roll_est.bias_raw, .roll_us=f->roll.offset,
        .angle_kp_q8=F103_ROLL_ANGLE_KP_Q8, .rate_kp_q4=F103_ROLL_KP_Q4,
        .rate_kd_q8=F103_ROLL_KD_Q8, .limit_us=f103_servo_limit(F103_ROLL_LIMIT_US),
        .acc_limit=F103_ROLL_ACC_LIMIT, .sign=F103_ROLL_SIGN,
        .mode=f103_roll_mode(f,s), .imu_flags=s->flags, .version=DART_ROLL_LOG_VERSION,
        .status=f->roll_est.bias_valid ? ROLL_LOG_BIAS_VALID : 0
    };
    for (unsigned i=0; i<4; ++i) {
        r->pending.pwm_us[i] = pwm_us[i];
        r->pending.neutral_us[i] = f103_neutral_us[i];
        if ((int32_t)pwm_us[i] - (int32_t)f103_neutral_us[i] != f->offset[i])
            r->pending.status |= ROLL_LOG_CLIPPED;
    }
    return emit;
}
#endif
