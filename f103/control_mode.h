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
#define F103_ROLL_STOP_US 0u      /* 0=全程启用滚转控制（1.20 s 后不再关闭，由混控器偏航优先将剩余行程分配给滚转） */
#define F103_ROLL_ANGLE_KP_Q8 1024 /* Kθ，单位 µs/°，Q8（4.00 µs/°，由 2.25 调硬） */
#define F103_ROLL_KP_Q4 8          /* Kω，单位 µs/(°/s)，Q4（0.50 µs/(°/s)，由 0.4375 微增维持阻尼比） */
#define F103_ROLL_KD_Q8 3          /* Kα，单位 µs/(°/s²)，Q8（0.01172 µs/(°/s²)） */
#define F103_ROLL_KI_Q4 160        /* Ki，单位 µs/(°·s)，Q4（10.0 µs/(°·s)，消除常值滚转偏置，0.8 s 前收敛至 2° 内） */
#define F103_ROLL_INT_START_US 120000u /* 触发 120 ms 后投入滚转积分，避开离架冲击防积分饱和 */
#define F103_ROLL_INT_LIMIT_US 60  /* 滚转积分输出限幅 ±60 µs（可覆盖实测 +30~32 µs 偏置的约 2 倍） */
#define F103_ROLL_LIMIT_US 375    /* 单路最大偏置 25°（375 µs，4 路物理余量最小 434 µs，无末级截断） */
#define F103_ROLL_SIGN 1
#define F103_ROLL_LPF_SHIFT 3     /* 速率一阶低通，时间常数约 8 ms */
#define F103_ROLL_DIFF_SHIFT 4    /* 微分用慢低通，时间常数 2^4 = 16 ms */
#define F103_ROLL_ACC_SHIFT 2     /* 加速度再平滑，约 4 ms */
#define F103_ROLL_ACC_LIMIT 10000 /* 加速度限幅 1000 °/s²（0.1 °/s² 单位） */
/* 非导引阶段偏航控制：
 *   - 首次导引接管前（0~0.8 s 前段）：以发射触发航向为 0°，运行偏航姿态闭环（角度 + 角速度 + 角加速度 + 积分）：
 *       yaw_r = clamp(Kψ·ψ_L + Kω·LPF(ωz) + Kα·dωz/dt + Ki·∫ψ_L dt, ±limit) · F103_GUIDE_SIGN_YAW
 *     ψ_L 为左偏正相对航向角，yaw_r > 0 输出 [+yaw_r, -yaw_r, -yaw_r, +yaw_r]（右转力矩，拉回 0°），
 *     将制导前相对航向角、角速度与角加速度全部闭环压零，消除发次间的常值偏置并保证接管前弹道一致性。
 *   - 导引介入后的丢目标释放/断流回退阶段：自动切回纯速率阻尼（Kψ=0, Kα=0, Ki=0），避免在已转向目标时被拉回发射零点。
 *   - 始终与滚转共用滚转优先混控器：先保障滚转共模行程与斜率，剩余余量分配给偏航，滚转挤压余量时冻结回退偏航积分。 */
#define F103_YAW_DAMP_ENABLE       1       /* 1=非导引阶段启用滚转优先偏航闭环（首导引前零位姿态闭环，导引后回退纯速率阻尼） */
#define F103_YAW_HOLD_ANGLE_KP_Q8  3072    /* 前段偏航角度比例 Kψ，单位 µs/°，Q8（3072 = 12.00 µs/°） */
#define F103_YAW_DAMP_KD_Q8        448     /* 前段偏航角速度阻尼 Kω，单位 µs/(°/s)，Q8（448 = 1.7500 µs/(°/s)） */
#define F103_YAW_HOLD_ACC_KD_Q8    8       /* 前段偏航角加速度阻尼 Kα，单位 µs/(°/s²)，Q8（8 = 0.03125 µs/(°/s²)） */
#define F103_YAW_HOLD_KI_Q4        560     /* 前段偏航角度积分 Ki，单位 µs/(°·s)，Q4（560 = 35.0 µs/(°·s)，消除常值偏航偏置） */
#define F103_YAW_HOLD_INT_START_US 120000u /* 触发 120 ms 后投入偏航积分，避开出膛导轨冲击防饱和 */
#define F103_YAW_HOLD_INT_LIMIT_US 80      /* 前段偏航积分输出限幅 ±80 µs（可覆盖 ±180 °/s² 常值气动/滚转耦合偏置） */
#define F103_YAW_DAMP_LIMIT_US     150     /* 前段偏航闭环独立限幅 ±150 µs（≈ ±10°），且受限于滚转剩余行程 */
#define F103_YAW_DAMP_LPF_SHIFT    3       /* 偏航速率一阶低通，时间常数约 8 ms，滤除出膛导轨振动尖峰 */
#define F103_YAW_HOLD_DIFF_SHIFT   4       /* 偏航微分慢低通，时间常数 2^4 = 16 ms */
#define F103_YAW_HOLD_ACC_SHIFT    2       /* 偏航角加速度再平滑，约 4 ms */
#define F103_YAW_HOLD_ACC_LIMIT    15000   /* 偏航角加速度限幅 1500 °/s²（0.1 °/s² 单位） */
/* 导引叠加在滚转共模上，丢目标释放或断流时撤掉俯仰和偏航。 */
#define F103_GUIDE_ENABLE 1           /* 1=允许叠加导引 */
#define F103_GUIDE_PITCH_ENABLE 1     /* 1=启用俯仰导引内环（1.30 s 后投入，与偏航组合超限时保持比例等比缩放至限幅） */
#define F103_GUIDE_PITCH_START_US 1300000u /* 相对发射触发 1.30 s 后投入俯仰控制，之前保持 P=0 不干扰弹道弧顶 */
/* 导引内环：α = Kw·Δω → M = I·α → δ = B⁺·M / (V/17)² → µs = 15δ
 * 基于 REC00026 实飞辩识（中末段空速 ~14 m/s、短周期固有频率 ~7.3–7.7 rad/s、实测舵机总滞后 ~25–30 ms）：
 *   - 速度调度基准 V 由 17.0 m/s 改按中末段实飞巡航速度 14.0 m/s（自动放大 (17/14)² ≈ 1.47×）；
 *   - 两轴内环增益对称设为 14.0 /s（Q4=224，贴近单轴理论 45° 相位裕度上限 ~14.3 /s）；
 *   - 等效标称增益 20.6 /s（为 REC00026 的 3.44×），在 0.15×～1.00× CFD 舵效不确定度下内/外环均保持正稳定裕度；
 *   - 配套斜率限幅放宽至 5 µs/ms（每 20 ms PWM 周期可达 100 µs ≈ 6.7°），避免大幅修正引入额外限速滞后。 */
#define F103_GUIDE_KW_PITCH_Q4 448 /* 俯仰内环 28.00 /s，Q4（等效 K_p=1.322 µs/(°/s)，约偏航 0.84×，末段平滑修垂偏） */
#define F103_GUIDE_KW_YAW_Q4 512   /* 偏航内环 32.00 /s，Q4（等效 K_r=1.5760 µs/(°/s)，由 REC00060 的 450 上调 +13.8%） */
#define F103_GUIDE_V10  140        /* 中末段巡航速度调度基准 14.0 m/s（单位 0.1 m/s，REC00026 实飞估速） */
#define F103_GUIDE_TIMEOUT_US 100000u
#define F103_GUIDE_MAX_US 375     /* 三轴混控单路最大偏置 25°（375 µs，4 路物理余量最小 434 µs，无末级截断） */
#define F103_GUIDE_ROLL_RESERVE_US 0 /* 0=偏航+俯仰组合优先（超限时保持 P:Y 比例等比缩放至恰好 375 µs，剩余行程分配给滚转） */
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

/* 滚转优先混控器：四路始终是 [r+a, r+b, r-a, r-b]。
 * 优先保证滚转共模 r 的行程与斜率，将剩余行程与剩余斜率分配给差模 (a, b)
 * （用于前段 0~0.8 s 滚转优先 + 偏航阻尼，以及导引释放/断流回退阶段）。 */
static inline void f103_mix_roll_priority_step(int32_t roll, int32_t a, int32_t b,
                                               int32_t limit, int32_t step, int32_t out[4])
{
    int32_t old = (out[0] + out[2]) / 2;
    int32_t old_a = out[0] - old, old_b = out[1] - old;
    roll = f103_clamp_us(roll, limit);

    /* 1) 先留出滚转行程，差模超出剩余行程时等比缩放。 */
    int32_t room = limit - f103_abs_us(roll);
    int32_t peak = f103_pair_peak(a, b);
    if (peak > room) {
        a = a * room / peak;
        b = b * room / peak;
    }

    /* 2) 若当前输出超出目标限幅，按原斜率退回较小的范围。 */
    int32_t old_peak = f103_pair_peak(old_a, old_b);
    int32_t previous_limit = f103_abs_us(old) + old_peak;
    if (previous_limit > limit + step) limit = previous_limit - step;

    /* 3) 单路最大变化 = |Δr| + max(|Δa|, |Δb|) ≤ step，且 |r| + peak ≤ limit。
     *    增大共模需要收回差模时，两者共享本拍斜率：2|Δr| ≤ 当前方向余量 + step。 */
    int32_t margin = limit - old_peak - (roll > old ? old : -old);
    int32_t max_delta = margin < step ? (margin + step) / 2 : step;
    if (max_delta < 0) max_delta = 0;

    /* 4) 撤销过期导引差模（如俯仰分量或超额偏航）时，给差模留出至少一半斜率，
     *    避免滚转剧烈抖动导致过期差模长期残留。 */
    int32_t diff_err = f103_pair_peak(a - old_a, b - old_b);
    int32_t old_pitch = (old_a + old_b) / 2;
    int32_t tgt_pitch = (a + b) / 2;
    if (diff_err && ((!a && !b) || (old_pitch != tgt_pitch) || old_peak > room)) {
        int32_t release = (step + 1) / 2;
        if (release > diff_err) release = diff_err;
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

/* 导引优先混控器：四路始终是 [r+a, r+b, r-a, r-b]。两对舵面共用 r，a、b 分别对应
 * pitch-yaw 和 pitch+yaw。跟踪阶段优先保证导引差模（俯仰关闭时即偏航优先），
 * 将剩余行程与剩余斜率分配给滚转共模。 */
static inline void f103_mix_step(int32_t roll, int32_t a, int32_t b,
                                 int32_t limit, int32_t step, int32_t out[4])
{
    int32_t old = (out[0] + out[2]) / 2;
    int32_t old_a = out[0] - old, old_b = out[1] - old;

    /* 1) 导引差模优先占用 ±limit（超出时等比缩放），剩余行程留给滚转共模。 */
    int32_t peak = f103_pair_peak(a, b);
    if (peak > limit) {
        a = a * limit / peak;
        b = b * limit / peak;
        peak = f103_pair_peak(a, b);
    }
    roll = f103_clamp_us(roll, limit - peak);

    /* 2) 纯滚转限幅可能大于导引限幅。切入时按原斜率退回较小的范围。 */
    int32_t old_peak = f103_pair_peak(old_a, old_b);
    int32_t previous_limit = f103_abs_us(old) + old_peak;
    if (previous_limit > limit + step) limit = previous_limit - step;

    /* 3) 单路最大变化 = |Δr| + max(|Δa|, |Δb|) ≤ step，且 |r| + peak ≤ limit。
     *    存在合法共模 r 的充要条件：peak_new ≤ limit、diff_step ≤ step，
     *    且 peak_new + diff_step ≤ limit - |old| + step。
     *    优先给差模最大合法步长（必要时迫使旧滚转同步退位）。 */
    int32_t budget = limit - f103_abs_us(old) + step;
    int32_t next_a = f103_slew_toward(old_a, a, step);
    int32_t next_b = f103_slew_toward(old_b, b, step);
    int32_t next_peak = f103_pair_peak(next_a, next_b);
    int32_t diff_step = f103_pair_peak(next_a - old_a, next_b - old_b);
    if (next_peak > limit || next_peak + diff_step > budget) {
        int32_t lo_d = old_peak > limit ? old_peak - limit : 0;
        int32_t hi_d = step - 1;
        while (lo_d < hi_d) {
            int32_t mid = (lo_d + hi_d + 1) / 2;
            int32_t ca = f103_slew_toward(old_a, a, mid);
            int32_t cb = f103_slew_toward(old_b, b, mid);
            int32_t cp = f103_pair_peak(ca, cb);
            int32_t cd = f103_pair_peak(ca - old_a, cb - old_b);
            if (cp <= limit && cp + cd <= budget) lo_d = mid;
            else hi_d = mid - 1;
        }
        next_a = f103_slew_toward(old_a, a, lo_d);
        next_b = f103_slew_toward(old_b, b, lo_d);
        next_peak = f103_pair_peak(next_a, next_b);
        diff_step = f103_pair_peak(next_a - old_a, next_b - old_b);
    }

    /* 4) 剩余斜率与剩余行程分配给滚转共模 r（保证 |r| ≤ limit - next_peak 且 |r-old| ≤ step - diff_step）。 */
    int32_t rem = step - diff_step;
    int32_t r_lim = limit - next_peak;
    int32_t r_lo = old - rem;
    if (r_lo < -r_lim) r_lo = -r_lim;
    int32_t r_hi = old + rem;
    if (r_hi > r_lim) r_hi = r_lim;
    int32_t r = roll < r_lo ? r_lo : roll > r_hi ? r_hi : roll;

    out[0] = r + next_a; out[2] = r - next_a;
    out[1] = r + next_b; out[3] = r - next_b;
}

/* 两列反对称，计算前两路就能生成两对差模。合并 Q16、Q4、Q8 及
 * 0.01 µs 换算后只取整一次，正负指令对称，避免向滚转共模引入舍入偏差。 */
static inline void f103_guide_apply_roll_reserve(int32_t roll, int32_t limit,
                                                 int32_t *a, int32_t *b)
{
    int32_t reserve = f103_abs_us(roll);
    if (reserve > F103_GUIDE_ROLL_RESERVE_US) reserve = F103_GUIDE_ROLL_RESERVE_US;
    int32_t diff_lim = limit - reserve;
    if (diff_lim < 0) diff_lim = 0;
    int32_t peak = f103_pair_peak(*a, *b);
    if (peak > diff_lim) {
        *a = *a * diff_lim / peak;
        *b = *b * diff_lim / peak;
    }
}

static inline void f103_guide_alloc_step(int32_t ep, int32_t ey, int32_t roll,
                                         int32_t out[4])
{
    const int32_t kq8 = F103_GUIDE_V10 * F103_GUIDE_V10 * 256 / (170 * 170);
    const int32_t divisor = (65536 * 16 / 256 * 100) * (kq8 ? kq8 : 1);
    int64_t p = (int64_t)f103_guide_bq(0, 0) * ep * F103_GUIDE_KW_PITCH_Q4;
    int64_t y = (int64_t)f103_guide_bq(1, 1) * ey * F103_GUIDE_KW_YAW_Q4;
    int32_t a = (int32_t)((p - y) / divisor);
    int32_t b = (int32_t)((p + y) / divisor);
    int32_t lim = f103_servo_limit(F103_GUIDE_MAX_US);
    f103_guide_apply_roll_reserve(roll, lim, &a, &b);
    f103_mix_step(roll, a, b, lim, F103_GUIDE_SLEW_US, out);
}

/* 方案 A 混控步进：俯仰沿用角速度内环，偏航执行 1 kHz 过载反馈 + 陀螺阻尼（1.2 s 后投入前馈）。
 * - ay_cmd_mmps2 / ay_filt_mmps2 均为向右为正（mm/s²）；
 * - r_dps10 为右转角速度（-gyro_z，0.1 °/s）；
 * - ff_enable=0 时旁路前馈，仅执行过载反馈与陀螺阻尼；
 * - 统一进入 f103_mix_step，偏航/导引优先（保留动态滚转防翻保底）、±375 µs 限幅与 5 µs/ms 斜率保护。 */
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
    int32_t a = p_us - y_us;
    int32_t b = p_us + y_us;
    int32_t lim = f103_servo_limit(F103_GUIDE_MAX_US);
    f103_guide_apply_roll_reserve(roll, lim, &a, &b);
    f103_mix_step(roll, a, b, lim, F103_GUIDE_SLEW_US, out);
}

static inline void f103_guide_pn_alloc_step(int32_t ep, int32_t ay_cmd_mmps2,
                                            int32_t ay_filt_mmps2, int32_t r_dps10,
                                            int32_t roll, int32_t out[4])
{
    f103_guide_pn_alloc_step_gated(ep, ay_cmd_mmps2, ay_filt_mmps2, r_dps10, 1u, roll, out);
}

typedef struct {
    int32_t lp_q, slow_q, acc_q; /* 高精度定点一阶低通累加器，消除有符号右移截断死区 */
    int32_t int_mdeg_ms;         /* 相对滚转角积分（0.001°·ms = 1e-6 °·s），抗饱和限幅 */
    int32_t int_us;              /* 积分项输出（µs），供抗饱和回退与观测 */
    int32_t lp, slow, acc, offset;
} f103_roll_state;

typedef struct {
    int32_t lp_q, slow_q, acc_q; /* 高精度定点一阶低通累加器，消除有符号右移截断死区 */
    int32_t int_mdeg_ms;         /* 相对偏航角积分（0.001°·ms = 1e-6 °·s），抗饱和限幅 */
    int32_t int_us;              /* 偏航积分项输出（µs），供滚转优先抗饱和回退与观测 */
    int32_t lp, slow, acc;       /* 低通后的 Z 轴左转角速度（0.1 °/s）、慢低通与角加速度（0.1 °/s²） */
    int32_t offset;              /* 右转正偏置（µs，对应 [+yaw_r, -yaw_r, -yaw_r, +yaw_r]） */
} f103_yaw_damp_state;

/* 1 kHz：wz10 单位 0.1 °/s（左正），angle_mdeg 单位 0.001°（左正），输出右转正偏置（µs）。
 * angle_kp_q8=0 且 acc_kd_q8=0 且 ki_q4=0 时退化为纯速率阻尼（用于导引后丢目标/断流回退）。 */
static inline int32_t f103_yaw_hold_step(f103_yaw_damp_state *st, int32_t wz10, int32_t angle_mdeg,
                                         int32_t kd_q8, int32_t acc_kd_q8, int32_t angle_kp_q8,
                                         int32_t ki_q4, int32_t int_enable, int32_t int_limit_us,
                                         int32_t limit_us, int32_t sign)
{
    st->lp_q += wz10 - (st->lp_q / (1 << F103_YAW_DAMP_LPF_SHIFT));
    st->lp = st->lp_q / (1 << F103_YAW_DAMP_LPF_SHIFT);
    st->slow_q += st->lp - (st->slow_q / (1 << F103_YAW_HOLD_DIFF_SHIFT));
    st->slow = st->slow_q / (1 << F103_YAW_HOLD_DIFF_SHIFT);
    /* 一阶低通稳态差 = τ·dω/dt，τ = 2^DIFF_SHIFT ms；acc 单位 0.1 °/s²。 */
    int32_t acc = (st->lp - st->slow) * 1000 / (1 << F103_YAW_HOLD_DIFF_SHIFT);
    st->acc_q += acc - (st->acc_q / (1 << F103_YAW_HOLD_ACC_SHIFT));
    st->acc = st->acc_q / (1 << F103_YAW_HOLD_ACC_SHIFT);
    if (st->acc > F103_YAW_HOLD_ACC_LIMIT) st->acc = F103_YAW_HOLD_ACC_LIMIT;
    else if (st->acc < -F103_YAW_HOLD_ACC_LIMIT) st->acc = -F103_YAW_HOLD_ACC_LIMIT;

    /* 在 1/2560 µs 单位用 64 位合并角度 P、速率 D、角加速度 α 三项，防大角度溢出。 */
    int64_t pd_sum = (int64_t)angle_mdeg * angle_kp_q8 / 100
                   + (int64_t)st->lp * kd_q8
                   + (int64_t)st->acc * acc_kd_q8;
    int32_t pd_us = (int32_t)((pd_sum + (pd_sum < 0 ? -1280 : 1280)) / 2560);

    int32_t prev_int = st->int_mdeg_ms;
    int32_t prev_int_us = st->int_us;
    if (ki_q4 > 0 && int_enable && int_limit_us > 0) {
        int32_t lim_mdeg_ms = (int32_t)((int64_t)int_limit_us * 16000000 / ki_q4);
        int64_t cand = (int64_t)prev_int + angle_mdeg;
        if (cand > lim_mdeg_ms) cand = lim_mdeg_ms;
        else if (cand < -lim_mdeg_ms) cand = -lim_mdeg_ms;
        int64_t inum = cand * ki_q4;
        int32_t cand_us = (int32_t)((inum + (inum < 0 ? -8000000 : 8000000)) / 16000000);
        int32_t total = pd_us + cand_us;
        /* 条件积分：未达总限幅或正在退饱和时才更新。 */
        if ((total < limit_us && total > -limit_us) ||
            (int64_t)(cand - prev_int) * (pd_us + prev_int_us) < 0) {
            st->int_mdeg_ms = (int32_t)cand;
            st->int_us = cand_us;
        }
    }
    int32_t u = f103_clamp_us((pd_us + st->int_us) * sign, limit_us);
    st->offset = u;
    return u;
}

/* 1 kHz 纯偏航速率阻尼包装（向后兼容及导引后回退调用）。 */
static inline int32_t f103_yaw_damp_step(f103_yaw_damp_state *st, int32_t wz10,
                                         int32_t kd_q8, int32_t limit_us, int32_t sign)
{
    return f103_yaw_hold_step(st, wz10, 0, kd_q8, 0, 0, 0, 0, 0, limit_us, sign);
}

/* 1 kHz：wx10 单位 0.1 °/s，angle_mdeg 单位 0.001°，输出四路同向 µs 偏置。
 * ki_q4=0 时退化为纯位置 PD；积分启用时带输出限幅与同向饱和冻结（抗积分饱和）。 */
static inline int32_t f103_roll_step_pid(f103_roll_state *st, int32_t wx10, int32_t angle_mdeg,
                                         int32_t kp_q4, int32_t kd_q8, int32_t angle_kp_q8,
                                         int32_t ki_q4, int32_t int_enable, int32_t int_limit_us,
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
    /* 先在 1/2560 µs 单位合并 P/D/α 三项，再叠加积分项并对称取整。 */
    int32_t pd_sum = angle_mdeg * angle_kp_q8 / 100
                   + st->lp * kp_q4 * 16 + st->acc * kd_q8;
    int32_t pd_us = (pd_sum + (pd_sum < 0 ? -1280 : 1280)) / 2560;
    int32_t prev_int = st->int_mdeg_ms;
    int32_t prev_int_us = st->int_us;
    if (ki_q4 > 0 && int_enable && int_limit_us > 0) {
        int32_t lim_mdeg_ms = (int32_t)((int64_t)int_limit_us * 16000000 / ki_q4);
        int64_t cand = (int64_t)prev_int + angle_mdeg;
        if (cand > lim_mdeg_ms) cand = lim_mdeg_ms;
        else if (cand < -lim_mdeg_ms) cand = -lim_mdeg_ms;
        int64_t inum = cand * ki_q4;
        int32_t cand_us = (int32_t)((inum + (inum < 0 ? -8000000 : 8000000)) / 16000000);
        int32_t total = pd_us + cand_us;
        /* 条件积分：未达总限幅或正在退饱和时才更新。 */
        if ((total < limit_us && total > -limit_us) ||
            (int64_t)(cand - prev_int) * (pd_us + prev_int_us) < 0) {
            st->int_mdeg_ms = (int32_t)cand;
            st->int_us = cand_us;
        }
    }
    int32_t u = (pd_us + st->int_us) * sign;
    if (u > limit_us) u = limit_us; else if (u < -limit_us) u = -limit_us;
    st->offset = u;
    return u;
}

static inline int32_t f103_roll_step(f103_roll_state *st, int32_t wx10, int32_t angle_mdeg,
                                     int32_t kp_q4, int32_t kd_q8, int32_t angle_kp_q8,
                                     int32_t limit_us, int32_t sign)
{
    return f103_roll_step_pid(st, wx10, angle_mdeg, kp_q4, kd_q8, angle_kp_q8,
                              0, 0, 0, limit_us, sign);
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
