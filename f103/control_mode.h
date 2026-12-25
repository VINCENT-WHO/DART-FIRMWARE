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
#define F103_FIRMWARE_VERSION "2.2.0-normal"
#else
#error "DART_F103_DEBUG_MODE must be 0 or 1"
#endif
enum { F103_PWM_EXPIRED = 1u, F103_IMU_EXPIRED = 2u };
/* 数组、调试命令和遥测始终按舵机 1..4（尾视左上、左下、右下、右上）排列。
 * U68 排针朝下、Type-C 朝右时，从左到右为 TIM2 CH4..CH1。只在输出时换序。 */
static const unsigned f103_servo_tim2_ch[4] = {4, 3, 2, 1};

static inline void f103_pwm_write(volatile uint32_t *const ccr[4], unsigned servo_idx, uint32_t us)
{
    *ccr[f103_servo_tim2_ch[servo_idx] - 1] = us;
}

static inline void f103_pwm_write_all(volatile uint32_t *const ccr[4], const uint32_t pulses[4],
                                      const int32_t offset[4])
{
    for (unsigned i = 0; i < 4; ++i) {
        int32_t us = (int32_t)pulses[i] + (offset ? offset[i] : 0);
        f103_pwm_write(ccr, i, (uint32_t)(us < 1000 ? 1000 : us > 2000 ? 2000 : us));
    }
}

/* 四路舵机中点（零位）脉宽，单位 µs（2026-12-25 pwm_neutral.json，按舵机编号排列）。
 * 标定关系：每 75 µs 约 5°，即 15 µs/°（按度数给舵偏时用这个换算）。
 * 修改后须重新编译并烧录控制板；正常模式上电以这些值输出，自动控制以此叠加偏置。 */
#define F103_NEUTRAL_US_1 1434u    /* 1 号左上 / PA3 实测中立点 */
#define F103_NEUTRAL_US_2 1436u    /* 2 号左下 / PA2 实测中立点 */
#define F103_NEUTRAL_US_3 1512u    /* 3 号右下 / PA1 实测中立点 */
#define F103_NEUTRAL_US_4 1561u    /* 4 号右上 / PA0 实测中立点 */
static const uint32_t f103_neutral_us[4] = {
    F103_NEUTRAL_US_1, F103_NEUTRAL_US_2, F103_NEUTRAL_US_3, F103_NEUTRAL_US_4,
};
/* 前段滚转：θ 为触发以来绕机体 X 轴的相对角，目标为 0°。
 * u = Kθ·θ + Kω·ωx + Kα·dωx/dt，四路正偏置产生负滚转力矩。
 * 角度 PD 的 D 项与速率环的 P 项共用 Kω，避免重复叠加阻尼。
 * 角度由独立观测量给出，取代原来延时投入、饱和时冻结的速率积分。 */
#define F103_ROLL_ENABLE 1        /* 1=前段滚转控制，导引接管后自动让位 */
#define F103_ROLL_ANGLE_KP_Q8 576 /* Kθ，单位 µs/°，Q8 */
#define F103_ROLL_KP_Q4 7         /* Kω，单位 µs/(°/s)，Q4 */
#define F103_ROLL_KD_Q8 3         /* Kα，单位 µs/(°/s²)，Q8 */
#define F103_ROLL_LIMIT_US 225    /* 单路最大偏置 15° */
#define F103_ROLL_SIGN 1
#define F103_ROLL_LPF_SHIFT 3     /* 速率一阶低通，时间常数约 8 ms */
#define F103_ROLL_DIFF_SHIFT 4    /* 微分用慢低通，时间常数 2^4 = 16 ms */
#define F103_ROLL_ACC_SHIFT 2     /* 加速度再平滑，约 4 ms */
#define F103_ROLL_ACC_LIMIT 10000 /* 加速度限幅 1000 °/s²（0.1 °/s² 单位） */
/* 导引：H750 发来角速度指令后直接驱动舵面；超时自动回到滚转环。 */
#define F103_GUIDE_ENABLE 1   /* 1=0.8s 后导引接管（追踪法） */
/* 导引内环：α = Kw·Δω → M = I·α → δ = B⁺·M / (V/17)² → µs = 15δ
 * 基于 REC00026 实飞辩识（中末段空速 ~14 m/s、短周期固有频率 ~7.3–7.7 rad/s、实测舵机总滞后 ~25–30 ms）：
 *   - 速度调度基准 V 由 17.0 m/s 改按中末段实飞巡航速度 14.0 m/s（自动放大 (17/14)² ≈ 1.47×）；
 *   - 两轴内环增益对称设为 14.0 /s（Q4=224，贴近单轴理论 45° 相位裕度上限 ~14.3 /s）；
 *   - 等效标称增益 20.6 /s（为 REC00026 的 3.44×），在 0.15×～1.00× CFD 舵效不确定度下内/外环均保持正稳定裕度；
 *   - 配套斜率限幅放宽至 5 µs/ms（每 20 ms PWM 周期可达 100 µs ≈ 6.7°），避免大幅修正引入额外限速滞后。 */
#define F103_GUIDE_KW_PITCH_Q4 224 /* 俯仰内环 14.0 /s，Q4 */
#define F103_GUIDE_KW_YAW_Q4 224   /* 偏航内环 14.0 /s，Q4（与俯仰对称，上限 ~229） */
#define F103_GUIDE_V10  140        /* 中末段巡航速度调度基准 14.0 m/s（单位 0.1 m/s，REC00026 实飞估速） */
#define F103_GUIDE_TIMEOUT_US 100000u
#define F103_GUIDE_MAX_US 225
/* 斜率限制 5 µs/ms（20 ms 内最多 100 µs ≈ 6.7°），兼顾响应速度与齿轮保护。 */
#define F103_GUIDE_SLEW_US 5
#define F103_GUIDE_SIGN_PITCH 1
#define F103_GUIDE_SIGN_YAW 1

/* BMI088 陀螺仪配置为 0x0F=0x00（±2000 °/s），换算为 0.1 °/s 单位。 */
static inline int32_t f103_gyro_raw_to_dps10(int32_t raw)
{
    return (raw * 20000) / 32768;
}

/* 舵位（尾视）：ch1 左上、ch2 左下、ch3 右下、ch4 右上。
 * 2026-12-15 实物复核修正：抬头（向上力矩）需四片舵面同时向上偏转，
 * 俯仰符号由此前误翻 ch1/ch4 的 [−,+,−,+] 修正为 [+,+,−,−]；偏航保持 [−,+,+,−]。
 * 两列幅值均做零耦合对称归一化（俯仰 ±20920、偏航 ±21812），使四片和与列点积均严格为 0，
 * 保证滚转/俯仰/偏航三轴严格正交、无净滚转及俯仰-偏航串扰。 */
static inline int32_t f103_guide_bq(unsigned ch, unsigned axis)
{
    static const int32_t bq[4][2] = {   /* [片][俯仰, 偏航] */
        {  20920, -21812 },              /* 1 号 左上 */
        {  20920,  21812 },              /* 2 号 左下 */
        { -20920,  21812 },              /* 3 号 右下 */
        { -20920, -21812 },              /* 4 号 右上 */
    };
    return (ch < 4u && axis < 2u) ? bq[ch][axis] : 0;
}

/* 导引及其交接均从上次已写入的通道偏置起步。 */
static inline int32_t f103_slew_toward(int32_t old, int32_t target, int32_t step)
{
    int32_t d = target - old;
    if (d > step) d = step;
    if (d < -step) d = -step;
    return old + d;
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
        out[i] = f103_slew_toward(out[i], v, slew_us);
    }
}

typedef struct {
    int32_t lp_q, slow_q, acc_q; /* 高精度定点一阶低通累加器，消除有符号右移截断死区 */
    int32_t lp, slow, acc, offset;
} f103_roll_state;

/* 1 kHz：wx10 单位 0.1 °/s，angle_mdeg 单位 0.001°，输出四路同向 µs 偏置。 */
static inline int32_t f103_roll_step(f103_roll_state *st, int32_t wx10, int32_t angle_mdeg,
                                     int32_t kp_q4, int32_t kd_q8, int32_t angle_kp_q8,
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
    /* 先在 1/2560 µs 单位合并三项，再对称取整，减少零点附近的死区。 */
    int32_t sum = angle_mdeg * angle_kp_q8 / 100
                + st->lp * kp_q4 * 16 + st->acc * kd_q8;
    int32_t u = ((sum + (sum < 0 ? -1280 : 1280)) / 2560) * sign;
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
