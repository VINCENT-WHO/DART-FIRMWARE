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
#define F103_FIRMWARE_VERSION "2.3.0-normal"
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
/* 全程滚转：θ 为触发以来绕机体 X 轴的相对角，目标为 0°。
 * u = Kθ·θ + Kω·ωx + Kα·dωx/dt，四路正偏置产生负滚转力矩。
 * 角度 PD 的 D 项与速率环的 P 项共用 Kω，避免重复叠加阻尼。
 * 角度由独立观测量给出，取代原来延时投入、饱和时冻结的速率积分。 */
#define F103_ROLL_ENABLE 1        /* 1=自动控制窗口内从触发起持续稳滚 */
#define F103_ROLL_STOP_US 1200000u /* 相对发射触发后停止滚转控制的时刻（1.20 s；0=全程启用），释放全部行程给偏航 */
#define F103_ROLL_ANGLE_KP_Q8 576 /* Kθ，单位 µs/°，Q8 */
#define F103_ROLL_KP_Q4 7         /* Kω，单位 µs/(°/s)，Q4 */
#define F103_ROLL_KD_Q8 3         /* Kα，单位 µs/(°/s²)，Q8 */
#define F103_ROLL_LIMIT_US 300    /* 单路最大偏置 20° */
#define F103_ROLL_SIGN 1
#define F103_ROLL_LPF_SHIFT 3     /* 速率一阶低通，时间常数约 8 ms */
#define F103_ROLL_DIFF_SHIFT 4    /* 微分用慢低通，时间常数 2^4 = 16 ms */
#define F103_ROLL_ACC_SHIFT 2     /* 加速度再平滑，约 4 ms */
#define F103_ROLL_ACC_LIMIT 10000 /* 加速度限幅 1000 °/s²（0.1 °/s² 单位） */
/* 导引叠加在滚转共模上，丢目标释放或断流时撤掉俯仰和偏航。 */
#define F103_GUIDE_ENABLE 1       /* 1=允许叠加导引 */
#define F103_GUIDE_PITCH_ENABLE 0 /* 0=暂时关闭俯仰导引与俯仰阻尼（P=0，全余量让给滚转+偏航）；1=恢复俯仰 */
/* 导引内环：α = Kw·Δω → M = I·α → δ = B⁺·M / (V/17)² → µs = 15δ
 * 基于 REC00026 实飞辩识（中末段空速 ~14 m/s、短周期固有频率 ~7.3–7.7 rad/s、实测舵机总滞后 ~25–30 ms）：
 *   - 速度调度基准 V 由 17.0 m/s 改按中末段实飞巡航速度 14.0 m/s（自动放大 (17/14)² ≈ 1.47×）；
 *   - 两轴内环增益对称设为 14.0 /s（Q4=224，贴近单轴理论 45° 相位裕度上限 ~14.3 /s）；
 *   - 等效标称增益 20.6 /s（为 REC00026 的 3.44×），在 0.15×～1.00× CFD 舵效不确定度下内/外环均保持正稳定裕度；
 *   - 配套斜率限幅放宽至 5 µs/ms（每 20 ms PWM 周期可达 100 µs ≈ 6.7°），避免大幅修正引入额外限速滞后。 */
#define F103_GUIDE_KW_PITCH_Q4 272 /* 俯仰内环 17.00 /s，Q4（暂由 F103_GUIDE_PITCH_ENABLE=0 屏蔽，恢复时保留原值） */
#define F103_GUIDE_KW_YAW_Q4 450   /* 偏航内环 28.125 /s，Q4（等效 K_r=1.3852 µs/(°/s)，REC00056 的 300 × 1.5） */
#define F103_GUIDE_V10  140        /* 中末段巡航速度调度基准 14.0 m/s（单位 0.1 m/s，REC00026 实飞估速） */
#define F103_GUIDE_TIMEOUT_US 100000u
#define F103_GUIDE_MAX_US 300     /* 三轴混控单路最大偏置 20° */
/* 斜率限制 5 µs/ms（20 ms 内最多 100 µs ≈ 6.7°），兼顾响应速度与齿轮保护。 */
#define F103_GUIDE_SLEW_US 5
#define F103_GUIDE_SIGN_PITCH 1
#define F103_GUIDE_SIGN_YAW 1

/* 方案 A 偏航过载反馈 PN + 陀螺阻尼内环参数（1 kHz，F103 定点实现）：
 *   u_yaw_right = (t >= 1.2 s ? Ka_ff * ay_cmd : 0) + Ka_fb * (ay_cmd - ay_R_filt) - Kd_r * r
 *   - ay_R_filt = LPF_15Hz(-(acc_y - acc_y_bias) * 9.80665)，1 kHz 一阶低通 a = 1/12 (tau = 11 ms, fc ≈ 14.5 Hz)
 *   - r = -gyro_z（右转角速度，°/s）
 *   - Y_f103 = -u_yaw_right（左转为正），与俯仰 P、滚转 R 共用同一正交混控器与斜率/限幅保护。 */
#define F103_PN_KA_FF_Q4        224      /* 过载前馈增益 Ka_ff = 14.00 µs/(m/s²)，Q4（原 28.0 乘 0.5） */
#define F103_PN_FF_START_US     1200000u /* 过载前馈启用时刻（相对发射触发 1.20 s，此前仅反馈 + 阻尼） */
#define F103_PN_KA_FB_Q4        352      /* 过载反馈增益 Ka_fb = 22.00 µs/(m/s²)，Q4 */
#define F103_PN_KD_R_Q8         236      /* 偏航陀螺阻尼 Kd_r = 0.921875 µs/(°/s)，Q8（标称 0.92） */
#define F103_PN_AY_LPF_DIV       12      /* 1 kHz 侧向加速度一阶低通分母（tau = 11 ms，fc ≈ 14.5 Hz） */
#define F103_PN_AY_BIAS_MAX_LSB  68      /* 静止窗 Y 轴加速度零偏保护上限（±68 LSB ≈ ±0.05 g） */

/* BMI088 陀螺仪配置为 0x0F=0x00（±2000 °/s），换算为 0.1 °/s 单位。 */
static inline int32_t f103_gyro_raw_to_dps10(int32_t raw)
{
    return (raw * 20000) / 32768;
}

/* BMI088 加速度计配置为 0x41=0x03（±24 g），换算为 mm/s²（24 * 9806.65 ≈ 235360）。 */
static inline int32_t f103_accel_raw_to_mmps2(int32_t raw)
{
    return (int32_t)(((int64_t)raw * 235360) / 32768);
}

/* 舵位（尾视）：ch1 左上、ch2 左下、ch3 右下、ch4 右上。
 * 2026-12-15 实物复核修正：抬头（向上力矩）需四片舵面同时向上偏转，
 * 俯仰符号由此前误翻 ch1/ch4 的 [−,+,−,+] 修正为 [+,+,−,−]；偏航保持 [−,+,+,−]。
 * 两列幅值均做零耦合对称归一化（俯仰 ±20920、偏航 ±21812），使四片和与列点积均严格为 0，
 * 三列指令正交，俯仰和偏航差模的均值均为零。 */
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

static inline int32_t f103_abs_us(int32_t x) { return x < 0 ? -x : x; }
static inline int32_t f103_clamp_us(int32_t x, int32_t limit)
{
    return x > limit ? limit : x < -limit ? -limit : x;
}

/* 中立点和限幅独立可调。按四路较小的物理余量收紧，避免末级截断破坏共模。 */
static inline int32_t f103_servo_limit(int32_t limit)
{
    for (unsigned i=0; i<4; ++i) {
        int32_t room = 500 - f103_abs_us((int32_t)f103_neutral_us[i] - 1500);
        if (room < limit) limit = room;
    }
    return limit;
}

static inline int32_t f103_pair_peak(int32_t a, int32_t b)
{
    return f103_abs_us(a) > f103_abs_us(b) ? f103_abs_us(a) : f103_abs_us(b);
}

/* 四路始终是 [r+a, r+b, r-a, r-b]。两对舵面共用 r，a、b 分别对应
 * pitch-yaw 和 pitch+yaw。跟踪、释放和断流用同一分配器，保持两对的均值相等。 */
static inline void f103_mix_step(int32_t roll, int32_t a, int32_t b,
                                 int32_t limit, int32_t step, int32_t out[4])
{
    int32_t old = (out[0] + out[2]) / 2;
    int32_t old_a = out[0] - old, old_b = out[1] - old;
    roll = f103_clamp_us(roll, limit);

    /* 先留出滚转行程，导引超出剩余行程时等比缩放。 */
    int32_t room = limit - f103_abs_us(roll);
    int32_t peak = f103_pair_peak(a, b);
    if (peak > room) {
        a = a * room / peak;
        b = b * room / peak;
    }

    int32_t old_peak = f103_pair_peak(old_a, old_b);
    /* 纯滚转限幅可能大于导引限幅。切入时按原斜率退回较小的范围。 */
    int32_t previous_limit = f103_abs_us(old) + old_peak;
    if (previous_limit > limit + step) limit = previous_limit - step;
    /* 单路最大变化 = |Δr| + max(|Δa|, |Δb|)。增大共模需要收回差模时，
     * 两者共享本拍的斜率，所以 2|Δr| ≤ 当前方向的余量 + step。 */
    int32_t margin = limit - old_peak - (roll > old ? old : -old);
    int32_t max_delta = margin < step ? (margin + step) / 2 : step;
    /* 撤销导引时给差模至少一半斜率，避免滚转突变导致过期的导引一直残留。 */
    if (!a && !b && old_peak) {
        int32_t release = (step + 1) / 2;
        if (release > old_peak) release = old_peak;
        if (max_delta > step - release) max_delta = step - release;
    }
    int32_t r = f103_slew_toward(old, roll, max_delta);
    int32_t remaining = step - f103_abs_us(r - old);
    /* 差模仅使用本拍实际可用的行程和剩余斜率。 */
    a = f103_slew_toward(old_a, a, remaining);
    b = f103_slew_toward(old_b, b, remaining);
    room = limit - f103_abs_us(r);
    a = f103_clamp_us(a, room);
    b = f103_clamp_us(b, room);
    out[0] = r + a; out[2] = r - a;
    out[1] = r + b; out[3] = r - b;
}

/* 两列反对称，计算前两路就能生成两对差模。合并 Q16、Q4、Q8 及
 * 0.01 µs 换算后只取整一次，正负指令对称，避免向滚转共模引入舍入偏差。 */
static inline void f103_guide_alloc_step(int32_t ep, int32_t ey, int32_t roll,
                                         int32_t out[4])
{
    const int32_t kq8 = F103_GUIDE_V10 * F103_GUIDE_V10 * 256 / (170 * 170);
    const int32_t divisor = (65536 * 16 / 256 * 100) * (kq8 ? kq8 : 1);
    int64_t p = (int64_t)f103_guide_bq(0, 0) * ep * F103_GUIDE_KW_PITCH_Q4;
    int64_t y = (int64_t)f103_guide_bq(1, 1) * ey * F103_GUIDE_KW_YAW_Q4;
    f103_mix_step(roll, (int32_t)((p-y)/divisor), (int32_t)((p+y)/divisor),
                  f103_servo_limit(F103_GUIDE_MAX_US), F103_GUIDE_SLEW_US, out);
}

/* 方案 A 混控步进：俯仰沿用角速度内环，偏航执行 1 kHz 过载反馈 + 陀螺阻尼（1.2 s 后投入前馈）。
 * - ay_cmd_mmps2 / ay_filt_mmps2 均为向右为正（mm/s²）；
 * - r_dps10 为右转角速度（-gyro_z，0.1 °/s）；
 * - ff_enable=0 时旁路前馈，仅执行过载反馈与陀螺阻尼；
 * - 统一进入 f103_mix_step，保留滚转优先、±300 µs 限幅与 5 µs/ms 斜率保护。 */
static inline int32_t f103_pn_yaw_us_gated(int32_t ay_cmd_mmps2, int32_t ay_filt_mmps2,
                                           int32_t r_dps10, unsigned ff_enable)
{
    int32_t ay_err = ay_cmd_mmps2 - ay_filt_mmps2;
    int32_t ka_ff_q4 = ff_enable ? F103_PN_KA_FF_Q4 : 0;
    int64_t num = ((int64_t)ka_ff_q4 * ay_cmd_mmps2 * 16
                 + (int64_t)F103_PN_KA_FB_Q4 * ay_err * 16
                 - (int64_t)F103_PN_KD_R_Q8 * r_dps10 * 100)
                 * F103_GUIDE_SIGN_YAW;
    return (int32_t)((num + (num < 0 ? -128000 : 128000)) / 256000);
}

static inline int32_t f103_pn_yaw_us(int32_t ay_cmd_mmps2, int32_t ay_filt_mmps2, int32_t r_dps10)
{
    return f103_pn_yaw_us_gated(ay_cmd_mmps2, ay_filt_mmps2, r_dps10, 1u);
}

static inline void f103_guide_pn_alloc_step_gated(int32_t ep, int32_t ay_cmd_mmps2,
                                                  int32_t ay_filt_mmps2, int32_t r_dps10,
                                                  unsigned ff_enable, int32_t roll, int32_t out[4])
{
    const int32_t kq8 = F103_GUIDE_V10 * F103_GUIDE_V10 * 256 / (170 * 170);
    const int32_t divisor = (65536 * 16 / 256 * 100) * (kq8 ? kq8 : 1);
    int32_t p_us = (int32_t)(((int64_t)f103_guide_bq(0, 0) * ep * F103_GUIDE_KW_PITCH_Q4) / divisor);
    int32_t y_us = -f103_pn_yaw_us_gated(ay_cmd_mmps2, ay_filt_mmps2, r_dps10, ff_enable);
    f103_mix_step(roll, p_us - y_us, p_us + y_us,
                  f103_servo_limit(F103_GUIDE_MAX_US), F103_GUIDE_SLEW_US, out);
}

static inline void f103_guide_pn_alloc_step(int32_t ep, int32_t ay_cmd_mmps2,
                                            int32_t ay_filt_mmps2, int32_t r_dps10,
                                            int32_t roll, int32_t out[4])
{
    f103_guide_pn_alloc_step_gated(ep, ay_cmd_mmps2, ay_filt_mmps2, r_dps10, 1u, roll, out);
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
