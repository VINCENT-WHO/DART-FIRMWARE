#ifndef DART_F103_FLIGHT_CONTROL_H
#define DART_F103_FLIGHT_CONTROL_H
#include "control_mode.h"
#include "auto_record.h"

/* 角度参考随本轮触发建立，独立于舵面控制权和速率滤波器。 */
typedef struct {
    int32_t bias_sum, bias_raw;
    unsigned bias_count, bias_valid;
    int32_t angle_udeg, prev_raw;
    uint32_t last_us;
    unsigned have_prev;
} f103_roll_estimate;

/* 约 0.9～1.1 g（±24 g 量程）且三轴各小于约 3 °/s。 */
static inline int f103_roll_still(const dart_imu *s)
{
    uint32_t norm2 = 0;
    for (unsigned i = 0; i < 3; ++i) {
        int32_t a = s->accel[i];
        norm2 += (uint32_t)(a * a);
        if (s->gyro[i] < -49 || s->gyro[i] > 49) return 0;
    }
    return norm2 >= 1229u * 1229u && norm2 <= 1502u * 1502u;
}

/* 就绪时每 128 个连续近静止样本更新一次单轴陀螺零偏，发射后冻结。 */
static inline void f103_axis_calibrate(f103_roll_estimate *r, const dart_imu *s,
                                       unsigned axis, unsigned ready)
{
    enum { samples = 128 };
    if (!ready || !f103_roll_still(s)) {
        r->bias_count = r->bias_sum = 0;
        return;
    }
    if (s->time_us - r->last_us > DART_AUTO_MAX_SAMPLE_GAP_US)
        r->bias_count = r->bias_sum = 0;
    r->last_us = s->time_us;
    r->bias_sum += s->gyro[axis];
    if (++r->bias_count == samples) {
        int32_t half = r->bias_sum < 0 ? -samples/2 : samples/2;
        r->bias_raw = (r->bias_sum + half) / samples;
        r->bias_valid = 1;
        r->bias_count = r->bias_sum = 0;
    }
}

/* 触发样本仅定零。从相邻有效样本的实际时间差做梯形积分，保留原始陀螺精度。
 * (前值 + 现值) / 2 × 2000 / 32768 × dt_us 得到微度。 */
static inline int32_t f103_axis_observe(f103_roll_estimate *r, const dart_imu *s, unsigned axis)
{
    int32_t raw = (int32_t)s->gyro[axis] - r->bias_raw;
    uint32_t dt_us = s->time_us - r->last_us;
    if (r->have_prev && dt_us <= DART_AUTO_MAX_SAMPLE_GAP_US) {
        r->angle_udeg += (int32_t)((int64_t)(r->prev_raw + raw) * dt_us * 1000 / 32768);
        /* 按最短方向回到初始姿态。舵面饱和不截断角度。 */
        if (r->angle_udeg > 180000000) r->angle_udeg -= 360000000;
        else if (r->angle_udeg < -180000000) r->angle_udeg += 360000000;
    }
    r->prev_raw = raw;
    r->last_us = s->time_us;
    r->have_prev = 1;
    return f103_gyro_raw_to_dps10(raw);
}

static inline void f103_roll_calibrate(f103_roll_estimate *r, const dart_imu *s, unsigned ready)
{
    f103_axis_calibrate(r, s, 0u, ready);
}

static inline int32_t f103_roll_observe(f103_roll_estimate *r, const dart_imu *s)
{
    return f103_axis_observe(r, s, 0u);
}

static inline void f103_yaw_calibrate(f103_roll_estimate *r, const dart_imu *s, unsigned ready)
{
    f103_axis_calibrate(r, s, 2u, ready);
}

static inline int32_t f103_yaw_observe(f103_roll_estimate *r, const dart_imu *s)
{
    return f103_axis_observe(r, s, 2u);
}

/* 方案 A 侧向加速度估计（1 kHz）：就绪静止窗消零偏，飞行中一阶低通（fc ≈ 14.5 Hz）。 */
typedef struct {
    int32_t bias_sum, bias_raw;
    unsigned bias_count, bias_valid;
    uint32_t cal_last_us;
    int32_t lpf_q, filt_mmps2; /* 右向侧向过载估计（mm/s²） */
} f103_ay_estimate;

static inline void f103_ay_calibrate(f103_ay_estimate *a, const dart_imu *s, unsigned ready)
{
    enum { samples = 128 };
    if (!ready || !f103_roll_still(s)) {
        a->bias_count = a->bias_sum = 0;
        return;
    }
    if (a->bias_count && (uint32_t)(s->time_us - a->cal_last_us) > DART_AUTO_MAX_SAMPLE_GAP_US)
        a->bias_count = a->bias_sum = 0;
    a->cal_last_us = s->time_us;
    a->bias_sum += s->accel[1];
    if (++a->bias_count == samples) {
        int32_t half = a->bias_sum < 0 ? -samples/2 : samples/2;
        int32_t b = (a->bias_sum + half) / samples;
        if (b > F103_PN_AY_BIAS_MAX_LSB) b = F103_PN_AY_BIAS_MAX_LSB;
        else if (b < -F103_PN_AY_BIAS_MAX_LSB) b = -F103_PN_AY_BIAS_MAX_LSB;
        a->bias_raw = b;
        a->bias_valid = 1;
        a->bias_count = a->bias_sum = 0;
    }
}

static inline int32_t f103_ay_filter_step(f103_ay_estimate *a, const dart_imu *s)
{
    /* +Y 向左，故向右气动侧向加速度 ay_R = -(acc_y - bias) * 9.80665。 */
    int32_t raw_mmps2 = -f103_accel_raw_to_mmps2((int32_t)s->accel[1] - a->bias_raw);
    a->lpf_q += raw_mmps2 - (a->lpf_q / F103_PN_AY_LPF_DIV);
    a->filt_mmps2 = a->lpf_q / F103_PN_AY_LPF_DIV;
    return a->filt_mmps2;
}

typedef struct {
    dart_trigger trigger;
    volatile unsigned launched;
    uint32_t launch_us;
    f103_roll_estimate roll_est;
    f103_roll_estimate yaw_est;
    f103_roll_state roll;
    f103_yaw_damp_state yaw_damp;
    f103_ay_estimate ay_est;
    int32_t offset[4];              /* 实际写入中立点的偏置 */
    volatile unsigned guiding;
    unsigned had_guide;             /* 本轮是否已进入过导引；为 1 后丢目标释放只做纯速率阻尼，不拉回发射 0° */
    unsigned roll_transition;
    /* 主循环关中断写，TIM3 读。 */
    volatile int16_t w10[2];
    volatile int16_t yaw_ay_mmps2;  /* 方案 A 偏航过载指令（mm/s²，右正） */
    volatile unsigned guide_is_pn;  /* 1=当前执行 DART_GUIDE_PN 方案 A 内环 */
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
    f->guide_is_pn = 0;
    f->w10[0] = pitch;
    f->w10[1] = yaw;
    f->yaw_ay_mmps2 = 0;
    f->guide_us = now;
    f->have_guide = 1;
}

static inline void f103_receive_guide_pn(f103_flight *f, int16_t pitch, int16_t yaw_ay_mmps2,
                                         uint32_t now)
{
    if (!f->launched) return;
    f->neutral_requested = 0;
    f->guide_is_pn = 1;
    f->w10[0] = pitch;
    f->w10[1] = 0;
    f->yaw_ay_mmps2 = yaw_ay_mmps2;
    f->guide_us = now;
    f->have_guide = 1;
}

/* 调用者在临界区内交付完整包。异常长度不能续期。 */
static inline void f103_guide_packet(f103_flight *f, const dart_packet *p, uint32_t now)
{
    if (!f->launched) return;
    if (p->type == DART_GUIDE_RELEASE && p->length == 0) {
        /* 正常丢目标只释放导引，不能清除滚转滤波器或覆盖强制回中。 */
        if (!f->neutral_requested) {
            f->have_guide = 0;
            f->guide_is_pn = 0;
            f->w10[0] = f->w10[1] = 0;
            f->yaw_ay_mmps2 = 0;
        }
    } else if (p->type == DART_GUIDE_NEUTRAL && p->length == 0) {
        f103_receive_guide(f, 0, 0, now);
        f->neutral_requested = 1;
    } else if (p->type == DART_GUIDE && p->length == 4) {
        int16_t pitch = (int16_t)(p->data[0] | (uint16_t)p->data[1] << 8);
        int16_t yaw = (int16_t)(p->data[2] | (uint16_t)p->data[3] << 8);
        f103_receive_guide(f, pitch, yaw, now);
    } else if (p->type == DART_GUIDE_PN && p->length == 4) {
        int16_t pitch = (int16_t)(p->data[0] | (uint16_t)p->data[1] << 8);
        int16_t yaw_ay = (int16_t)(p->data[2] | (uint16_t)p->data[3] << 8);
        f103_receive_guide_pn(f, pitch, yaw_ay, now);
    }
}

static inline void f103_neutral(f103_flight *f)
{
    f->guiding = 0;
    f->roll_transition = 0;
    memset(f->offset, 0, sizeof(f->offset));
    memset(&f->roll, 0, sizeof(f->roll));
    memset(&f->yaw_damp, 0, sizeof(f->yaw_damp));
    f->ay_est.lpf_q = f->ay_est.filt_mmps2 = 0;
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
    unsigned ready = valid && led == DART_LED_ARMED;
    f103_launch_step(f, ready, s);
    if (!valid || !f->launched) {
#if F103_ROLL_ENABLE
        if (!f->launched) f103_roll_calibrate(&f->roll_est, s, ready);
        f->roll_est.have_prev = 0; /* 坏样本立即回中，保留已观测的相对角，不跨缺口积分。 */
#endif
#if F103_YAW_DAMP_ENABLE
        if (!f->launched) f103_yaw_calibrate(&f->yaw_est, s, ready);
        f->yaw_est.have_prev = 0;
#endif
#if F103_GUIDE_ENABLE
        if (!f->launched) f103_ay_calibrate(&f->ay_est, s, ready);
#endif
        f103_neutral(f);
        return;
    }
    int32_t u = 0;
#if F103_ROLL_ENABLE
    /* 从触发至会话结束，叠加或撤销导引时都保留滚转零点和滤波状态。 */
    int32_t wx10 = f103_roll_observe(&f->roll_est, s);
    int32_t angle_mdeg = f->roll_est.angle_udeg / 1000;
    int32_t prev_roll_int = f->roll.int_mdeg_ms;
    int32_t prev_roll_int_us = f->roll.int_us;
    int32_t roll_int_en = (uint32_t)(s->time_us - f->launch_us) >= F103_ROLL_INT_START_US;
    u = f103_roll_step_pid(&f->roll, wx10, angle_mdeg,
                           F103_ROLL_KP_Q4, F103_ROLL_KD_Q8, F103_ROLL_ANGLE_KP_Q8,
                           F103_ROLL_KI_Q4, roll_int_en, F103_ROLL_INT_LIMIT_US,
                           f103_servo_limit(F103_ROLL_LIMIT_US), F103_ROLL_SIGN);
#if F103_ROLL_STOP_US > 0u
    /* 保留滚转观测量与滤波日志更新，但在截止时刻后将滚转指令归零，避免末段挤压偏航行程。 */
    if ((uint32_t)(s->time_us - f->launch_us) >= F103_ROLL_STOP_US) {
        u = 0;
        f->roll.offset = 0;
    }
#endif
#endif
    int32_t yaw_r = 0;
#if F103_YAW_DAMP_ENABLE
    int32_t prev_yaw_int = 0, prev_yaw_int_us = 0;
    unsigned yaw_pre_guide = 0;
#endif
#if F103_GUIDE_ENABLE
    /* 1 kHz 侧向加速度低通自触发起持续预热，确保 0.8 s 接管时零瞬态。 */
    int32_t ay_filt_mmps2 = f103_ay_filter_step(&f->ay_est, s);
    if (f->have_guide && (uint32_t)(s->time_us - f->guide_us) >= F103_GUIDE_TIMEOUT_US) {
        f->have_guide = f->neutral_requested = f->guide_is_pn = 0;
        f->yaw_ay_mmps2 = 0;
    }
    unsigned guide_active = (led == DART_LED_RECORDING && f->have_guide);
#else
    unsigned guide_active = 0;
#endif
#if F103_YAW_DAMP_ENABLE
    /* 1 kHz 偏航观测与滤波自触发起持续更新。
     * 首次导引接管前：角度 + 角速度 + 角加速度 + 积分零位保持（ψ→0°, r→0, α→0）；
     * 导引介入及之后丢目标/断流释放：清积分并仅保留纯速率阻尼，绝不把已转向目标的弹头拉回发射 0°。 */
    int32_t wz10 = f103_yaw_observe(&f->yaw_est, s);
    yaw_pre_guide = (!f->had_guide && !guide_active);
    prev_yaw_int = f->yaw_damp.int_mdeg_ms;
    prev_yaw_int_us = f->yaw_damp.int_us;
    if (yaw_pre_guide) {
        int32_t yaw_mdeg = f->yaw_est.angle_udeg / 1000;
        int32_t yaw_int_en = (uint32_t)(s->time_us - f->launch_us) >= F103_YAW_HOLD_INT_START_US;
        yaw_r = f103_yaw_hold_step(&f->yaw_damp, wz10, yaw_mdeg,
                                   F103_YAW_DAMP_KD_Q8, F103_YAW_HOLD_ACC_KD_Q8,
                                   F103_YAW_HOLD_ANGLE_KP_Q8, F103_YAW_HOLD_KI_Q4,
                                   yaw_int_en, F103_YAW_HOLD_INT_LIMIT_US,
                                   F103_YAW_DAMP_LIMIT_US, F103_GUIDE_SIGN_YAW);
    } else {
        f->yaw_damp.int_mdeg_ms = 0;
        f->yaw_damp.int_us = 0;
        yaw_r = f103_yaw_hold_step(&f->yaw_damp, wz10, 0,
                                   F103_YAW_DAMP_KD_Q8, 0, 0, 0, 0, 0,
                                   F103_YAW_DAMP_LIMIT_US, F103_GUIDE_SIGN_YAW);
    }
#endif
#if F103_GUIDE_ENABLE
    if (guide_active) {
        if (f->neutral_requested) {
            f103_neutral(f);
            f->roll_transition = 1;
            return;
        }
        f->had_guide = 1;
        /* 右手系绕 +Y 为低头正（REC00020 实飞验证：低头 gyro[1]>0、抬头 gyro[1]<0）；
         * w10[0] 以抬头为正，取 -gyro[1] 作为抬头角速度反馈，保证俯仰内环为负反馈。 */
        int32_t ep = 0;
#if F103_GUIDE_PITCH_ENABLE
        if ((uint32_t)(s->time_us - f->launch_us) >= F103_GUIDE_PITCH_START_US)
            ep = (f->w10[0] - (-f103_gyro_raw_to_dps10(s->gyro[1]))) * F103_GUIDE_SIGN_PITCH;
#endif
        f->roll_transition = 1;
        if (f->guide_is_pn) {
            int32_t r_dps10 = -f103_gyro_raw_to_dps10(s->gyro[2]);
            unsigned ff_enable = (uint32_t)(s->time_us - f->launch_us) >= F103_PN_FF_START_US;
            f103_guide_pn_alloc_step_gated(ep, f->yaw_ay_mmps2, ay_filt_mmps2, r_dps10,
                                           ff_enable, u, f->offset);
        } else {
            int32_t ey = (f->w10[1] - f103_gyro_raw_to_dps10(s->gyro[2])) * F103_GUIDE_SIGN_YAW;
            f103_guide_alloc_step(ep, ey, u, f->offset);
        }
#if F103_ROLL_ENABLE
        /* 偏航/导引优先占满行程导致滚转被实际余量裁剪时，同向积分回退防止末段积分饱和。 */
        int32_t r_app = (f->offset[0] + f->offset[2]) / 2;
        int32_t diff_pk = f103_pair_peak(f->offset[0] - r_app, f->offset[1] - r_app);
        if (f103_abs_us(u) + diff_pk > f103_servo_limit(F103_GUIDE_MAX_US) &&
            (int64_t)(f->roll.int_mdeg_ms - prev_roll_int) * (u * F103_ROLL_SIGN) > 0) {
            f->roll.int_mdeg_ms = prev_roll_int;
            f->roll.int_us = prev_roll_int_us;
        }
#endif
        f->guiding = 1;
        return;
    }
#endif
    f->guiding = 0;
    /* 非导引阶段（0~0.8 s 前段及导引释放/断流后）：滚转优先，剩余行程与斜率叠加偏航闭环。 */
    const int32_t roll_lim = f103_servo_limit(F103_ROLL_LIMIT_US);
#if F103_YAW_DAMP_ENABLE
    /* 滚转优先挤占偏航余量时，同向回退偏航积分防止前段积分饱和。 */
    if (yaw_pre_guide && f103_abs_us(u) + f103_abs_us(yaw_r) > roll_lim &&
        (int64_t)(f->yaw_damp.int_mdeg_ms - prev_yaw_int) * (yaw_r * F103_GUIDE_SIGN_YAW) > 0) {
        f->yaw_damp.int_mdeg_ms = prev_yaw_int;
        f->yaw_damp.int_us = prev_yaw_int_us;
    }
#endif
    if (f->roll_transition) {
        f103_mix_roll_priority_step(u, yaw_r, -yaw_r, roll_lim, F103_GUIDE_SLEW_US, f->offset);
        int32_t room = roll_lim - f103_abs_us(u);
        int32_t y_eff = f103_clamp_us(yaw_r, room);
        if (f->offset[0] == u + y_eff && f->offset[1] == u - y_eff &&
            f->offset[2] == u - y_eff && f->offset[3] == u + y_eff)
            f->roll_transition = 0;
    } else {
#if F103_YAW_DAMP_ENABLE
        int32_t cur_r = (f->offset[0] + f->offset[2]) / 2;
        int32_t cur_a = f->offset[0] - cur_r, cur_b = f->offset[1] - cur_r;
        if (yaw_r || cur_a || cur_b) {
            f103_mix_roll_priority_step(u, yaw_r, -yaw_r, roll_lim, F103_GUIDE_SLEW_US, f->offset);
        } else {
            for (unsigned i = 0; i < 4; ++i) f->offset[i] = u;
        }
#else
        for (unsigned i = 0; i < 4; ++i) f->offset[i] = u;
#endif
    }
}
#endif
