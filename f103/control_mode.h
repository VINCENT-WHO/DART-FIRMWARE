#ifndef DART_F103_CONTROL_MODE_H
#define DART_F103_CONTROL_MODE_H
#include <stdint.h>
#include <string.h>

typedef enum { F103_MODE_NORMAL = 0, F103_MODE_DEBUG = 1 } f103_mode;
/* 模式由固件构建决定，不由电脑或H750命令切换；默认正常运行。 */
#ifndef DART_F103_DEBUG_MODE
#define DART_F103_DEBUG_MODE 0
#endif
#if DART_F103_DEBUG_MODE == 1
#define F103_BOOT_MODE F103_MODE_DEBUG
#define F103_FIRMWARE_VERSION "2.1.0-debug"
#elif DART_F103_DEBUG_MODE == 0
#define F103_BOOT_MODE F103_MODE_NORMAL
#define F103_FIRMWARE_VERSION "2.1.0-normal"
#else
#error "DART_F103_DEBUG_MODE must be 0 or 1"
#endif
enum { F103_PWM_EXPIRED = 1u, F103_IMU_EXPIRED = 2u };
/* 四路舵机中点（零位）脉宽，单位 µs，采用 2026-12-13 逐路标定结果。
 * 标定关系：每 75 µs 约 5°，即 15 µs/°（按度数给舵偏时用这个换算）。
 * 修改后须重新编译并烧录控制板；正常模式上电以这些值输出，自动控制以此叠加偏置。 */
#define F103_NEUTRAL_US_1 1379u    /* CH1 / PA0 实测中立点 */
#define F103_NEUTRAL_US_2 1458u    /* CH2 / PA1 实测中立点 */
#define F103_NEUTRAL_US_3 1500u    /* CH3 / PA2 实测中立点 */
#define F103_NEUTRAL_US_4 1511u    /* CH4 / PA3 实测中立点 */
/* 触发判据：X 轴加速度绝对值 >3g，连续 20ms。±24g 量程 32768 LSB -> 3g = 4096。 */
#define F103_TRIGGER_AXIS_LSB 4096
static const uint32_t f103_neutral_us[4] = {
    F103_NEUTRAL_US_1, F103_NEUTRAL_US_2, F103_NEUTRAL_US_3, F103_NEUTRAL_US_4,
};
/* 滚转角速度闭环（PD + 弱积分）：
 *   u = kp·ωx + kd·(dωx/dt) + Ki·∫ωx dt，四路同向偏置。
 *   D 项用"低通差分"估计角加速度；积分只用来消常值偏置，所以取小值。
 *   单位：kp µs/(°/s)（Q4），kd µs/(°/s²)（Q8），Ki µs/度（Q8）。
 *   以下参数已按 ±2000°/s 陀螺量程对齐与 D 项 /2560 修正做等价换算，
 *   保持与原实飞调参（REC00182）一致的物理控制增益。 */
#define F103_ROLL_ENABLE 1        /* 1=前段滚转控制，导引接管后自动让位 */
#define F103_ROLL_KP_Q4 24        /* 1.5 µs/(°/s)（原 96÷4，等效原物理增益） */
#define F103_ROLL_KD_Q8 13        /* 0.051 µs/(°/s²)（原 5×10÷4，等效原物理增益） */
#define F103_ROLL_KI_Q8 448       /* 1.75 µs/度（原 1792÷4，等效原物理增益） */
#define F103_ROLL_LIMIT_US 225    /* 单路最大偏置 15° */
#define F103_ROLL_INT_LIMIT 150000 /* 积分累积限 ±15°（0.1°/s·ms 单位，约 ±26 µs） */
#define F103_ROLL_INT_DELAY_MS 200 /* 触发后 200ms 才投入积分 */
#define F103_ROLL_SIGN 1
#define F103_ROLL_LPF_SHIFT 3     /* 速率一阶低通，时间常数约 8 ms */
#define F103_ROLL_DIFF_SHIFT 4    /* 微分用慢低通，时间常数 2^4 = 16 ms */
#define F103_ROLL_ACC_SHIFT 2     /* 加速度再平滑，约 4 ms */
#define F103_ROLL_ACC_LIMIT 10000 /* 加速度限幅 1000 °/s²（0.1 °/s² 单位，D 最多约 50µs） */
/* 导引：H750 发来角速度指令后直接驱动舵面；超时自动回到滚转环。 */
#define F103_GUIDE_ENABLE 1   /* 1=0.8s 后导引接管（追踪法） */
/* 导引内环：α = Kw·Δω → M = I·α → δ = B⁺·M / (V/17)² → µs = 15δ
 * Kw 取理论安全值：一阶环 + 纯延迟，相位裕度 45° → K·τ = π/4，τ≈55ms（上限 ~14.3/s）。
 * bq 俯仰与偏航舵效量级相同，修复 ±2000°/s 换算后将偏航内环先回调至与俯仰对称的 8.0/s
 * （原 916÷4 = 229 即 14.3/s 为上限，实测若偏航偏慢可在此区间上调）。 */
#define F103_GUIDE_KW_PITCH_Q4 128 /* 俯仰内环 8.0 /s，Q4 */
#define F103_GUIDE_KW_YAW_Q4 128   /* 偏航内环 8.0 /s，Q4（待实测微调，上限 ~229） */
#define F103_GUIDE_V10  170        /* 实测初速 17.0 m/s（单位 0.1 m/s），与 CFD 标定速度一致 */
#define F103_GUIDE_TIMEOUT_US 100000u
#define F103_GUIDE_MAX_US 225
/* 斜率限制 3 µs/ms（20ms 内最多 60 µs），抑制舵机抖动。 */
#define F103_GUIDE_SLEW_US 3
#define F103_GUIDE_SIGN_PITCH 1
/* 固定指令测试：1=忽略收到的包，用下面的常量持续驱动舵面（台架观测用）。 */
#define F103_GUIDE_TEST 0
#define F103_GUIDE_TEST_WY10 0      /* 俯仰指令 0 */
#define F103_GUIDE_TEST_WZ10 (-2000) /* 偏航指令 -200°/s（画面最左，已到限幅） */
#define F103_GUIDE_SIGN_YAW 1

/* BMI088 陀螺仪配置为 0x0F=0x00（±2000 °/s），换算为 0.1 °/s 单位。 */
static inline int32_t f103_gyro_raw_to_dps10(int16_t raw)
{
    return ((int32_t)raw * 20000) / 32768;
}

/* 舵位（尾视）：ch1 左上、ch2 左下、ch3 右下、ch4 右上。
 * 保留 2026-12-12 手持实测符号（俯仰 [−,+,−,+]、偏航 [−,+,+,−]，待台架复核），
 * 并对俯仰列扣除共模偏置使四片和严格为 0（消除纯俯仰时的净滚转耦合，总俯仰舵效与正交性不变）。 */
static inline int32_t f103_guide_bq(unsigned ch, unsigned axis)
{
    static const int32_t bq[4][2] = {   /* [片][俯仰, 偏航] */
        { -20920, -22670 },              /* 1 号 左上 */
        {  20920,  20953 },              /* 2 号 左下 */
        { -20920,  22670 },              /* 3 号 右下 */
        {  20920, -20953 },              /* 4 号 右上 */
    };
    return (ch < 4u && axis < 2u) ? bq[ch][axis] : 0;
}

/* 导引内环单步力矩分配：输出更新到 out[4]（相对中立点 µs 偏置，含限幅与斜率限制）。 */
static inline void f103_guide_alloc_step(int32_t ep, int32_t ey, uint32_t v10,
                                         int32_t kw_pitch_q4, int32_t kw_yaw_q4,
                                         int32_t max_us, int32_t slew_us, int32_t out[4])
{
    uint32_t kq8 = v10 * v10 * 256u / (170u * 170u);
    if (!kq8) kq8 = 1u;
    for (unsigned i = 0; i < 4u; ++i) {
        int32_t u100 = ((f103_guide_bq(i, 0u) * ep) >> 16) * kw_pitch_q4 / 16
                     + ((f103_guide_bq(i, 1u) * ey) >> 16) * kw_yaw_q4 / 16; /* 0.01 µs */
        u100 = (u100 * 256) / (int32_t)kq8;                                  /* ÷(V/17)² */
        int32_t v = u100 / 100;                                              /* µs */
        if (v > max_us) v = max_us; else if (v < -max_us) v = -max_us;
        int32_t d = v - out[i];
        if (d > slew_us) d = slew_us; else if (d < -slew_us) d = -slew_us;
        out[i] += d;
    }
}

typedef struct {
    int32_t lp_q, slow_q, acc_q; /* 高精度定点一阶低通累加器，消除有符号右移截断死区 */
    int32_t lp, slow, acc, integ, offset;
} f103_roll_state;

/* 滚转 PD+I 单步更新（1 kHz）：wx10 单位 0.1 °/s，返回四路同向 µs 偏置。 */
static inline int32_t f103_roll_step(f103_roll_state *st, int32_t wx10, unsigned since_arm_ms,
                                     int32_t kp_q4, int32_t kd_q8, int32_t ki_q8,
                                     int32_t limit_us, int32_t sign)
{
    st->lp_q += wx10 - (st->lp_q / (1 << F103_ROLL_LPF_SHIFT));
    st->lp = st->lp_q / (1 << F103_ROLL_LPF_SHIFT);
    st->slow_q += st->lp - (st->slow_q / (1 << F103_ROLL_DIFF_SHIFT));
    st->slow = st->slow_q / (1 << F103_ROLL_DIFF_SHIFT);
    /* 一阶低通稳态差 = τ·dω/dt，τ = 2^DIFF_SHIFT ms；acc 单位 0.1 °/s²。 */
    int32_t acc = (st->lp - st->slow) * 1000 / (1 << F103_ROLL_DIFF_SHIFT);
    st->acc_q += acc - (st->acc_q / (1 << F103_ROLL_ACC_SHIFT));
    st->acc = st->acc_q / (1 << F103_ROLL_ACC_SHIFT);
    if (st->acc > F103_ROLL_ACC_LIMIT) st->acc = F103_ROLL_ACC_LIMIT;
    else if (st->acc < -F103_ROLL_ACC_LIMIT) st->acc = -F103_ROLL_ACC_LIMIT;
    int32_t up = (st->lp * kp_q4) / 160;        /* 比例项，µs（lp 为 0.1 °/s，kp 为 Q4） */
    int32_t ud = (st->acc * kd_q8) / 2560;      /* 微分项，µs（acc 为 0.1 °/s²，kd 为 Q8） */
    if (since_arm_ms > F103_ROLL_INT_DELAY_MS) {
        int32_t sat = 0, pu = up + ud;
        if (pu >= limit_us) sat = 1; else if (pu <= -limit_us) sat = -1;
        if (!((sat > 0 && wx10 > 0) || (sat < 0 && wx10 < 0))) {
            st->integ += wx10;
            if (st->integ > F103_ROLL_INT_LIMIT) st->integ = F103_ROLL_INT_LIMIT;
            else if (st->integ < -F103_ROLL_INT_LIMIT) st->integ = -F103_ROLL_INT_LIMIT;
        }
    }
    int32_t ui = (st->integ * ki_q8) / 2560000; /* 积分项，µs */
    int32_t u = (up + ud + ui) * sign;
    if (u > limit_us) u = limit_us; else if (u < -limit_us) u = -limit_us;
    st->offset = u;
    return u;
}
typedef struct {
    f103_mode mode;
    unsigned pwm_requested, imu_requested, watching;
    uint32_t pulses[4], last_manual_ms, imu_started_ms;
} f103_control;

static inline void f103_control_init(f103_control *c, f103_mode mode)
{
    memset(c, 0, sizeof(*c));
    c->mode = mode;
    c->pwm_requested = c->imu_requested = c->watching = mode == F103_MODE_NORMAL;
    for (unsigned i = 0; i < 4; ++i) c->pulses[i] = f103_neutral_us[i];
}
static inline int f103_control_pwm(f103_control *c, unsigned on, uint32_t now)
{
    if (c->mode != F103_MODE_DEBUG) return 0;
    c->pwm_requested = on;
    c->last_manual_ms = now;
    return 1;
}
static inline int f103_control_pulse(f103_control *c, unsigned channel, unsigned us, uint32_t now)
{
    if (c->mode != F103_MODE_DEBUG || channel < 1 || channel > 4 || us < 1000 || us > 2000) return 0;
    c->pulses[channel - 1] = us;
    c->last_manual_ms = now;
    return 1;
}
/* START/WATCH在正常模式仅确认持续流；STOP只结束H750的记录窗口。
 * 调试模式可单独启停IMU，也允许与PWM并行。NULL表示非IMU命令。 */
static inline const char *f103_control_imu(f103_control *c, const char *text,
                                         unsigned ready, uint32_t now)
{
    if (!strcmp(text, "IMU STOP")) {
        if (c->mode == F103_MODE_NORMAL) return ready ? "IMU CONTINUOUS" : "IMU STOPPED";
        c->imu_requested = c->watching = 0;
        return "IMU STOPPED";
    }
    unsigned watch = !strcmp(text, "IMU WATCH");
    if (!watch && strcmp(text, "IMU START")) return NULL;
    if (!ready) return "IMU ERROR ID/CONFIG/CLOCK";
    if (c->mode == F103_MODE_DEBUG) {
        c->imu_requested = 1; c->watching = watch; c->imu_started_ms = now;
    }
    return watch ? "IMU WATCHING" : "IMU STARTED";
}
static inline unsigned f103_control_poll(f103_control *c, uint32_t now)
{
    unsigned expired = 0;
    if (c->mode != F103_MODE_DEBUG) return 0;
    if (c->pwm_requested && (uint32_t)(now - c->last_manual_ms) >= 3000u) {
        c->pwm_requested = 0; expired |= F103_PWM_EXPIRED;
    }
    if (c->imu_requested && !c->watching && (uint32_t)(now - c->imu_started_ms) >= 12000u) {
        c->imu_requested = 0; expired |= F103_IMU_EXPIRED;
    }
    return expired;
}
#endif
