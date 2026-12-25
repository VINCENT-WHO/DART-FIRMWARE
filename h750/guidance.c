#include "guidance.h"
#include <math.h>
#include <string.h>

/* 两状态卡尔曼（角度/速率，或距离/径向速度），H=[1,0]，过程噪声取常量。 */
typedef struct { float x0, x1; float p00, p01, p11; } kf2;

static void kf2_init(kf2 *k, float p0, float p1)
{
    memset(k, 0, sizeof(*k));
    k->p00 = p0; k->p11 = p1;
}

static void kf2_predict(kf2 *k, float dt, float q_acc)
{
    k->x0 += k->x1 * dt;
    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float p00 = k->p00 + dt * (2.0f * k->p01 + dt * k->p11) + q_acc * (dt3 * (1.0f / 3.0f));
    float p01 = k->p01 + dt * k->p11 + q_acc * (dt2 * 0.5f);
    float p11 = k->p11 + q_acc * dt;
    k->p00 = p00; k->p01 = p01; k->p11 = p11;
}

static void kf2_update(kf2 *k, float meas, float r)
{
    float y = meas - k->x0;
    float s = k->p00 + r;
    if (s <= 0.0f) return;
    float k0 = k->p00 / s, k1 = k->p01 / s;
    k->x0 += k0 * y;
    k->x1 += k1 * y;
    /* H=[1,0]，三项都必须取预测协方差。用 R/S 避免 1-K0 的消减误差。 */
    float scale = r / s;
    k->p11 -= k1 * k->p01;
    k->p01 *= scale;
    k->p00 *= scale;
}

/* 各通道的滤波器与内部状态 */
static kf2 k_los_yaw, k_los_pitch, k_range;
static float los_lp[2];          /* 视线角低通状态（rad） */
static uint32_t lost_us;         /* 连续丢目标累计时间 */

static int primed, range_primed;
void guide_reset(guide_state *g)
{
    memset(g, 0, sizeof(*g));
    kf2_init(&k_los_yaw, GUIDE_LOS_R, 4.0f);
    kf2_init(&k_los_pitch, GUIDE_LOS_R, 4.0f);
    kf2_init(&k_range, GUIDE_RANGE_R, 100.0f);
    los_lp[0] = los_lp[1] = 0.0f;
    lost_us = 0;
    primed = 0;
    range_primed = 0;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

int guide_step(guide_state *g)
{
    /* 即使其他调用者直接送入早期观测，也不推进视线角、距离或丢失计时。 */
    if (g->since_trigger_us < guide_vision_start_us(1)) {
        g->active = 0;
        return 0;
    }
    float dt = (float)g->dt_us * 1e-6f;
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.060f) dt = 0.060f;


    /* 先做预测，再按本帧是否有测量做更新。 */
    kf2_predict(&k_los_yaw, dt, GUIDE_LOS_Q_ACC);
    kf2_predict(&k_los_pitch, dt, GUIDE_LOS_Q_ACC);
    kf2_predict(&k_range, dt, GUIDE_RANGE_Q_ACC);

    if (g->found) {
        const float d2r = 0.0174532925f;
        /* 视线角：相机光轴相对镖体有固定俯仰安装角，先扣掉。 */
        float yaw = g->yaw_deg * d2r;
        float pitch = (g->pitch_deg - GUIDE_CAM_TILT_DEG) * d2r;
        /* 一阶低通去噪：alpha = dt / (tau + dt)，时间常数 GUIDE_LOS_LP_MS。 */
        if (!primed) {
            los_lp[0] = yaw; los_lp[1] = pitch;
            k_los_yaw.x0 = yaw; k_los_yaw.x1 = 0.0f;
            k_los_yaw.p00 = GUIDE_LOS_R; k_los_yaw.p01 = 0.0f; k_los_yaw.p11 = 4.0f;
            k_los_pitch.x0 = pitch; k_los_pitch.x1 = 0.0f;
            k_los_pitch.p00 = GUIDE_LOS_R; k_los_pitch.p01 = 0.0f; k_los_pitch.p11 = 4.0f;
            primed = 1;
        }
        float alpha = dt * 1000.0f / (GUIDE_LOS_LP_MS + dt * 1000.0f);
        los_lp[0] += (yaw - los_lp[0]) * alpha;
        los_lp[1] += (pitch - los_lp[1]) * alpha;
        kf2_update(&k_los_yaw, los_lp[0], GUIDE_LOS_R);
        kf2_update(&k_los_pitch, los_lp[1], GUIDE_LOS_R);

        /* 距离：面积反算，只在面积落在可信区间时更新。 */
        float area = g->area_px2;
        if (area > GUIDE_AREA_MIN && area < GUIDE_AREA_MAX) {
            float r = powf(GUIDE_K_A / area, 1.0f / GUIDE_P_R);
            if (r > GUIDE_RANGE_MIN && r < GUIDE_RANGE_MAX) {
                if (!range_primed) {                    /* 首次有效测量：直接置位 */
                    k_range.x0 = r; k_range.x1 = 0.0f;
                    k_range.p00 = GUIDE_RANGE_R; k_range.p01 = 0.0f; k_range.p11 = 100.0f;
                    range_primed = 1;
                } else {
                    kf2_update(&k_range, r, GUIDE_RANGE_R);
                }
            }
        }
    }

    g->range_m = k_range.x0;
    /* 径向速度 x1：接近时为正（距离减小 → x1 = -dr/dt，卡尔曼里 x1 是 dr/dt） */
    g->vc_mps = -k_range.x1;
    g->los_rate_yaw = k_los_yaw.x1;
    g->los_rate_pitch = k_los_pitch.x1;

    /* 视觉已启动，但到达接管时间之前只滤波，不出指令（包括回中）。 */
    if (g->since_trigger_us < GUIDE_START_US) {
        g->active = 0;
        return 0;
    }

    /* 只保持实际下发过的跟踪指令。未锁定或超时后持续请求回中。 */
    if (!g->found) {
        lost_us += g->dt_us;
        if (!g->active || g->neutral || lost_us > (uint32_t)(GUIDE_LOST_HOLD_MS * 1000.0f)) {
            g->neutral = 1;
            g->w10[0] = 0; g->w10[1] = 0;
            g->w_ref_yaw = g->w_ref_pitch = 0.0f;
        }
        g->active = 1;
        return 1;
    }
    lost_us = 0;
    g->neutral = 0;

    /* 追踪法：ω_ref = Kq · q（q 为视线角，经卡尔曼滤波）。
     * 右偏为正 → 绕 +Z 负角速度，所以 yaw 通道取负号；抬头为正。 */
    const float r2d = 57.2957795f;
    float w_ref_yaw = -GUIDE_KQ * k_los_yaw.x0 * r2d;
    float w_ref_pitch = GUIDE_KQ * k_los_pitch.x0 * r2d;

    /* 输出角速度指令（0.1 °/s）。内环在 F103 上以 1 kHz 用陀螺闭环，
     * 视觉的 20 ms 延迟因此只作用于慢速外环，不进入内环。 */
    g->w_ref_yaw = w_ref_yaw;
    g->w_ref_pitch = w_ref_pitch;
    g->w10[0] = (int16_t)lroundf(clampf(w_ref_pitch, -GUIDE_W_MAX_DPS, GUIDE_W_MAX_DPS) * 10.0f);
    g->w10[1] = (int16_t)lroundf(clampf(w_ref_yaw,   -GUIDE_W_MAX_DPS, GUIDE_W_MAX_DPS) * 10.0f);
    g->active = 1;
    return 1;
}
