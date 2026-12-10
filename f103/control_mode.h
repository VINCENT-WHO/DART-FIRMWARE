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
/* 四路舵机中点（零位）脉宽，单位 µs，由逐路实测确定（本轮标定结果）。
 * 标定关系：每 75 µs 约 5°，即 15 µs/°（按度数给舵偏时用这个换算）。
 * 修改这四个值后必须重新编译并烧录控制板；正常模式上电即锁定到这四个值。 */
#define F103_NEUTRAL_US_1 1540u    /* 1号中立点（已定标） */
#define F103_NEUTRAL_US_2 1400u    /* 2号中立点（已定标） */
#define F103_NEUTRAL_US_3 1400u    /* 3号中立点（已定标） */
#define F103_NEUTRAL_US_4 1580u    /* 4号中立点（已定标） */
static const uint32_t f103_neutral_us[4] = {
    F103_NEUTRAL_US_1, F103_NEUTRAL_US_2, F103_NEUTRAL_US_3, F103_NEUTRAL_US_4,
};
/* 滚转角速度闭环（PD + 弱积分）：
 *   u = kp·ωx + kd·(dωx/dt) + Ki·∫ωx dt，四路同向偏置。
 *   D 项用"低通差分"估计角加速度；积分只用来消常值偏置，所以取小值。
 *   单位：kp µs/(°/s)（Q4），kd µs/(°/s²)（Q8），Ki µs/度（Q8）。 */
#define F103_ROLL_ENABLE 1        /* 1=前段滚转控制，导引接管后自动让位 */
#define F103_ROLL_KP_Q4 96        /* 6.0 µs/(°/s) */
#define F103_ROLL_KD_Q8 5         /* 0.02 µs/(°/s²)，降高频抖震 */
#define F103_ROLL_KI_Q8 1792      /* 7.0 µs/度（与 REC00182 一致） */
#define F103_ROLL_LIMIT_US 225    /* 单路最大偏置 15° */
#define F103_ROLL_INT_LIMIT 150000 /* 积分累积限 ±15°（约 ±30 µs） */
#define F103_ROLL_INT_DELAY_MS 200 /* 触发后 200ms 才投入积分 */
#define F103_ROLL_SIGN 1
#define F103_ROLL_LPF_SHIFT 3     /* 速率一阶低通，时间常数约 8 ms */
#define F103_ROLL_DIFF_SHIFT 4    /* 微分用慢低通，时间常数 2^4 = 16 ms */
#define F103_ROLL_ACC_SHIFT 2     /* 加速度再平滑，约 4 ms */
#define F103_ROLL_ACC_LIMIT 1000  /* 加速度限幅 °/s²（D 最多贡献 50µs） */
/* 触发后到这个时刻滚转环完全关闭（四路回中立），之后只由导引接管。 */
#define F103_ROLL_OFF_MS 1300u
/* 比例导引：H750 发来四路偏置后直接驱动舵面；超时自动回到滚转环。 */
#define F103_GUIDE_ENABLE 1   /* 1=允许导引接管（1.3s 后关滚转） */
/* 导引内环：α = Kw·Δω → M = I·α → δ = B⁺·M / (V/17)² → µs = 15δ
 * Kw 取理论最大值：一阶环 + 纯延迟，相位裕度 45° → K·τ = π/4，τ≈55ms。 */
#define F103_GUIDE_KW_PITCH_Q4 160 /* 俯仰内环 10.0 /s，Q4（比理论最大降 30%） */
#define F103_GUIDE_KW_YAW_Q4 916   /* 偏航内环 57.2 /s = 14.3×4，补偿偏航效率不足 */
#define F103_GUIDE_V10  100        /* 假设速度 10.0 m/s（单位 0.1 m/s） */
#define F103_GUIDE_TIMEOUT_US 100000u
#define F103_GUIDE_MAX_US 225
/* 内环 P：δ_us = K · (ω_ref − ω)，K = 0.3°/°/s × 15µs/° = 4.5 µs/(°/s)，
 * 即 0.45 µs 每 0.1°/s；Q8 定点。斜率限制 3 µs/ms（20ms 内 60 µs）。 */
#define F103_GUIDE_K_US_Q8 115    /* 旧等权混控增益，已不使用 */
#define F103_GUIDE_SLEW_US 3
#define F103_GUIDE_SIGN_PITCH 1
/* 固定指令测试：1=忽略收到的包，用下面的常量持续驱动舵面（台架观测用）。 */
#define F103_GUIDE_TEST 0
#define F103_GUIDE_TEST_WY10 0      /* 俯仰指令 0 */
#define F103_GUIDE_TEST_WZ10 (-2000) /* 偏航指令 -200°/s（画面最左，已到限幅） */
#define F103_GUIDE_SIGN_YAW 1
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
