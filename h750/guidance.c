#include "guidance.h"
#include <math.h>
#include <string.h>

/* 两状态卡尔曼（俯仰/回退偏航视线角，或距离/径向速度），H=[1,0]，过程噪声取常量。 */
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

/* 变步长二状态卡尔曼水平惯性视线角速率观测器（方案 A 外环滤波，状态 [λ_deg, λ̇_dps]） */
typedef struct {
    uint8_t  state;          /* GUIDE_AB_* */
    uint8_t  reject_cnt;
    uint8_t  frozen;
    uint8_t  have_unwrap;
    kf2      kf;             /* x0=lam_hat (deg), x1=lam_dot_hat (deg/s) */
    float    last_unwrap;    /* 上一次展开后的观测角，防止 ±180° 跳变 */
    uint32_t last_cap_us;    /* 上一次被采信有效帧的 since_trigger_us */
} pn_kf_observer;

/* 各通道的滤波器与内部状态 */
static kf2 k_los_yaw, k_los_pitch, k_range;
static float los_lp[2];          /* 视线角低通状态（rad） */
static uint32_t lost_us;         /* 连续丢目标累计时间 */
static pn_kf_observer pn_obs;
static pn_kf_observer pn_pitch_obs;

static int primed, range_primed;

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* [-90°, +90°] 高精度余弦近似（误差 < 1e-6，不额外引入 libm cosf 占 Flash）。 */
static float fast_cos_deg(float deg)
{
    float d = clampf(deg, -90.0f, 90.0f);
    float x = d * 0.0174532925f;
    float x2 = x * x;
    return 1.0f - x2 * (0.5f - x2 * ((1.0f / 24.0f) - x2 * (1.0f / 720.0f)));
}

/* 重力曲率补偿俯仰 PN-Rate：
 *   无垂偏弹道抛物线满足 λ̇_el,ballistic = -g·cos(el)/(2·V0)、q_ballistic = -g·cos(el)/V0 = 2·λ̇_el,ballistic；
 *   故 q_cmd = N_p·λ̇_el + (N_p - 2)·g·cos(el)/(2·V0) 在零垂偏时恰好匹配自然弹道低头率（P=0 不误压低头），
 *   偏高时平滑低头、偏低时平滑抬头。 */
static float pn_pitch_rate_cmd_dps(const pn_kf_observer *o, uint32_t since_trigger_us)
{
    if (since_trigger_us < GUIDE_PITCH_START_US || o->state < GUIDE_AB_RUNNING)
        return 0.0f;
    float ld_g_dps = (9.80665f * fast_cos_deg(o->kf.x0) / (2.0f * GUIDE_PN_PITCH_V0_MPS)) * 57.2957795f;
    float q_cmd = GUIDE_PN_PITCH_RATE_N * o->kf.x1 + (GUIDE_PN_PITCH_RATE_N - 2.0f) * ld_g_dps;
    return clampf(q_cmd, -GUIDE_PN_PITCH_RATE_MAX_DPS, GUIDE_PN_PITCH_RATE_MAX_DPS);
}

static float unwrap_deg(float raw_deg, float ref_deg)
{
    float d = raw_deg - ref_deg;
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return ref_deg + d;
}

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
    memset(&pn_obs, 0, sizeof(pn_obs));
    memset(&pn_pitch_obs, 0, sizeof(pn_pitch_obs));
}

static void pn_kf_init_anchor(pn_kf_observer *o, float lam_meas, uint32_t cap_us)
{
    o->kf.x0 = lam_meas;
    o->kf.x1 = 0.0f;
    o->kf.p00 = GUIDE_PN_KF_R_DEG2;
    o->kf.p01 = 0.0f;
    o->kf.p11 = GUIDE_PN_KF_INIT_P11;
    o->last_cap_us = cap_us;
    o->reject_cnt = 0;
    o->state = GUIDE_AB_INIT1;
}

/* 更新变步长二状态卡尔曼惯性视线观测器；返回本帧是否被残差门限拒收。 */
static uint8_t pn_kf_step(pn_kf_observer *o, int found, float lam_raw_deg,
                          float area_px2, uint32_t cap_us, uint32_t miss_us,
                          float *lam_unwrapped_out)
{
    uint8_t rejected = 0;

    /* 末段冻结：进入撞击前约 60 ms（时间或近距面积越阈）锁存冻结标志。 */
    if (!o->frozen) {
        if (cap_us >= GUIDE_PN_FREEZE_US ||
            (found && cap_us >= GUIDE_START_US && area_px2 >= GUIDE_PN_FREEZE_AREA_PX2)) {
            o->frozen = 1;
        }
    }

    float lam_meas = lam_raw_deg;
    if (found) {
        if (o->have_unwrap) lam_meas = unwrap_deg(lam_raw_deg, o->last_unwrap);
        o->last_unwrap = lam_meas;
        o->have_unwrap = 1;
    }
    if (lam_unwrapped_out) *lam_unwrapped_out = found ? lam_meas : o->kf.x0;

    if (o->frozen) {
        /* 冻结期保持 λ̇_hat 不更新，防止近距 1/R 发散与视差打满舵。 */
        return 0;
    }

    if (found) {
        if (o->state == GUIDE_AB_UNINIT) {
            pn_kf_init_anchor(o, lam_meas, cap_us);
        } else {
            uint32_t d_us = cap_us - o->last_cap_us;
            float dt_v = (float)d_us * 1e-6f;
            if (dt_v > 0.25f) {
                /* 间隔过长，重新初始化避免跨大缺口虚假差分。 */
                pn_kf_init_anchor(o, lam_meas, cap_us);
            } else if (dt_v > 0.005f) {
                if (o->state == GUIDE_AB_INIT1) {
                    o->kf.x1 = clampf((lam_meas - o->kf.x0) / dt_v,
                                      -GUIDE_PN_INIT_LD_MAX_DPS, GUIDE_PN_INIT_LD_MAX_DPS);
                    o->kf.x0 = lam_meas;
                    /* 两点差分初始化对应的精确协方差（含 dt_v 过程噪声项）。 */
                    o->kf.p00 = GUIDE_PN_KF_R_DEG2;
                    o->kf.p01 = GUIDE_PN_KF_R_DEG2 / dt_v;
                    o->kf.p11 = (2.0f * GUIDE_PN_KF_R_DEG2) / (dt_v * dt_v) + GUIDE_PN_KF_Q_ACC * dt_v;
                    o->last_cap_us = cap_us;
                    o->reject_cnt = 0;
                    o->state = GUIDE_AB_RUNNING;
                } else {
                    /* 在副本上按真实间隔 dt_v 预测，被拒收时不污染已提交状态与协方差。 */
                    kf2 pred = o->kf;
                    kf2_predict(&pred, dt_v, GUIDE_PN_KF_Q_ACC);
                    float res = lam_meas - pred.x0;
                    float s = pred.p00 + GUIDE_PN_KF_R_DEG2;
                    float gate = 3.0f * sqrtf(s > 0.0f ? s : 0.0f);
                    if (gate < GUIDE_PN_RES_GATE_DEG) gate = GUIDE_PN_RES_GATE_DEG;
                    if (fabsf(res) <= gate) {
                        kf2_update(&pred, lam_meas, GUIDE_PN_KF_R_DEG2);
                        pred.x1 = clampf(pred.x1, -GUIDE_PN_LD_MAX_DPS, GUIDE_PN_LD_MAX_DPS);
                        o->kf = pred;
                        o->reject_cnt = 0;
                        o->last_cap_us = cap_us;
                    } else {
                        rejected = 1;
                        if (++o->reject_cnt >= GUIDE_PN_REJECT_RESET) {
                            pn_kf_init_anchor(o, lam_meas, cap_us);
                        }
                    }
                }
            }
        }
    } else if (o->state == GUIDE_AB_RUNNING && miss_us > GUIDE_PN_DECAY_START_US) {
        /* 短丢帧（≤150 ms）保持 λ̇_hat 不衰减，恢复帧由 KF 按真实 dt_v 自动增大增益拉齐；
         * 连续丢帧超过 150 ms 后平滑衰减归零，避免释放前硬跳变。 */
        o->kf.x1 *= GUIDE_PN_DECAY_FAST;
    }

    return rejected;
}

int guide_step(guide_state *g)
{
    /* 即使其他调用者直接送入早期观测，也不推进视线角、距离、α-β 或丢失计时。 */
    if (g->since_trigger_us < guide_vision_start_us(1)) {
        g->active = 0;
        g->use_pn = (GUIDE_YAW_MODE == 1) ? 1 : 0;
        return 0;
    }
    float dt = (float)g->dt_us * 1e-6f;
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.060f) dt = 0.060f;

    /* 预测两状态卡尔曼（俯仰、距离及回退偏航） */
    kf2_predict(&k_los_yaw, dt, GUIDE_LOS_Q_ACC);
    kf2_predict(&k_los_pitch, dt, GUIDE_LOS_Q_ACC);
    kf2_predict(&k_range, dt, GUIDE_RANGE_Q_ACC);

    if (g->found) {
        const float d2r = 0.0174532925f;
        float yaw = g->yaw_deg * d2r;
        float pitch = (g->pitch_deg - GUIDE_CAM_TILT_DEG) * d2r;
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
                if (!range_primed) {
                    k_range.x0 = r; k_range.x1 = 0.0f;
                    k_range.p00 = GUIDE_RANGE_R; k_range.p01 = 0.0f; k_range.p11 = 100.0f;
                    range_primed = 1;
                } else {
                    kf2_update(&k_range, r, GUIDE_RANGE_R);
                }
            }
        }
    }

    /* 偏航与俯仰变步长二状态 KF 惯性视线观测器：自 0.70 s 视觉启动起同步预热。 */
    uint32_t next_lost_us = g->found ? 0u : (lost_us + g->dt_us);
    float lam_input_deg = g->los_inertial_valid ? g->los_horiz_deg : g->yaw_deg;
    float lam_unwrapped = 0.0f;
    uint8_t rejected = pn_kf_step(&pn_obs, g->found, lam_input_deg, g->area_px2,
                                  g->since_trigger_us, next_lost_us, &lam_unwrapped);
    float el_input_deg = g->los_inertial_valid ? g->los_el_deg : (g->pitch_deg - GUIDE_CAM_TILT_DEG);
    float el_unwrapped = 0.0f;
    (void)pn_kf_step(&pn_pitch_obs, g->found, el_input_deg, g->area_px2,
                     g->since_trigger_us, next_lost_us, &el_unwrapped);

    const float d2r = 0.0174532925f;
#if GUIDE_YAW_MODE != 2
    const float r2d = 57.2957795f;
#endif
    g->range_m = k_range.x0;
    g->vc_mps = -k_range.x1;
    g->los_rate_pitch = (GUIDE_YAW_MODE != 0) ? (pn_pitch_obs.kf.x1 * d2r) : k_los_pitch.x1;
    g->lam_meas_deg = lam_unwrapped;
    g->lam_hat_deg = pn_obs.kf.x0;
    g->lam_dot_hat_dps = pn_obs.kf.x1;
    g->ab_state = pn_obs.frozen ? GUIDE_AB_FROZEN : pn_obs.state;
    g->pn_frozen = pn_obs.frozen;
    g->pn_rejected = rejected;
    g->los_rate_yaw = (GUIDE_YAW_MODE != 0) ? (pn_obs.kf.x1 * d2r) : k_los_yaw.x1;
    g->use_pn = (GUIDE_YAW_MODE == 1) ? 1 : 0;

    /* 视觉已启动，但到达接管时间之前只预热滤波，不出指令（包括释放）。 */
    if (g->since_trigger_us < GUIDE_START_US) {
        g->active = 0;
        g->ay_cmd_mps2 = 0.0f;
        g->ay_cmd_mmps2 = 0;
        return 0;
    }

    if (!g->found) {
        lost_us = next_lost_us;
        if (!g->active || g->release || lost_us > (uint32_t)(GUIDE_LOST_HOLD_MS * 1000.0f)) {
            g->release = 1;
            g->w10[0] = 0; g->w10[1] = 0;
            g->w_ref_yaw = g->w_ref_pitch = 0.0f;
            g->ay_cmd_mps2 = 0.0f;
            g->ay_cmd_mmps2 = 0;
            g->active = 1;
            return 1;
        }
#if GUIDE_YAW_MODE == 1
        /* 丢帧滑行期间俯仰保持上一帧指令，偏航按保持/衰减/冻结后的 λ̇_hat 更新过载指令。 */
        float ay_cmd = clampf(GUIDE_PN_N * GUIDE_PN_V0_MPS * (pn_obs.kf.x1 * d2r),
                              -GUIDE_PN_AY_MAX_MPS2, GUIDE_PN_AY_MAX_MPS2);
        g->ay_cmd_mps2 = ay_cmd;
        g->ay_cmd_mmps2 = (int16_t)lroundf(ay_cmd * 1000.0f);
#elif GUIDE_YAW_MODE == 2
        /* 丢帧滑行期间偏航与俯仰（>=1.30 s）均按保持/衰减/冻结后的 λ̇_hat 更新 PN-Rate 角速率指令。 */
        float q_cmd = pn_pitch_rate_cmd_dps(&pn_pitch_obs, g->since_trigger_us);
        g->w_ref_pitch = q_cmd;
        g->w10[0] = (int16_t)lroundf(q_cmd * 10.0f);
        float r_cmd = clampf(GUIDE_PN_RATE_N * pn_obs.kf.x1,
                             -GUIDE_PN_RATE_MAX_DPS, GUIDE_PN_RATE_MAX_DPS);
        g->w_ref_yaw = -r_cmd;
        g->w10[1] = (int16_t)lroundf(-r_cmd * 10.0f);
        g->ay_cmd_mps2 = 0.0f;
        g->ay_cmd_mmps2 = 0;
#endif
        g->active = 1;
        return 1;
    }
    lost_us = 0;
    g->release = 0;

#if GUIDE_YAW_MODE == 1
    /* 俯仰：1.30 s 起采用重力补偿 PN-Rate；之前输出 0。 */
    float q_cmd_pn = pn_pitch_rate_cmd_dps(&pn_pitch_obs, g->since_trigger_us);
    g->w_ref_pitch = q_cmd_pn;
    g->w10[0] = (int16_t)lroundf(q_cmd_pn * 10.0f);
    /* 方案 A（过载反馈 PN）：ay_cmd = clamp(N' · V0 · λ̇_hat, ±ay_max)，右正。 */
    float ay_cmd = clampf(GUIDE_PN_N * GUIDE_PN_V0_MPS * (pn_obs.kf.x1 * d2r),
                          -GUIDE_PN_AY_MAX_MPS2, GUIDE_PN_AY_MAX_MPS2);
    g->ay_cmd_mps2 = ay_cmd;
    g->ay_cmd_mmps2 = (int16_t)lroundf(ay_cmd * 1000.0f);
    /* 同时记录原追踪法等价参考仅作日志对比（不作为控制输出）。 */
    float w_ref_yaw_diag = -GUIDE_KQ * k_los_yaw.x0 * r2d;
    g->w_ref_yaw = w_ref_yaw_diag;
    g->w10[1] = (int16_t)lroundf(clampf(w_ref_yaw_diag, -GUIDE_W_MAX_DPS, GUIDE_W_MAX_DPS) * 10.0f);
#elif GUIDE_YAW_MODE == 2
    /* 方案 B（PN-Rate 直接角速率）：
     *   - 偏航（0.80 s 起）：r_cmd = clamp(N_rate · λ̇_hat, ±r_max) 右正，左正下发 w10[1]；
     *   - 俯仰（1.30 s 起）：重力补偿 PN-Rate q_cmd，抬头正下发 w10[0]；1.30 s 前为 0。 */
    float q_cmd = pn_pitch_rate_cmd_dps(&pn_pitch_obs, g->since_trigger_us);
    g->w_ref_pitch = q_cmd;
    g->w10[0] = (int16_t)lroundf(q_cmd * 10.0f);
    float r_cmd = clampf(GUIDE_PN_RATE_N * pn_obs.kf.x1,
                         -GUIDE_PN_RATE_MAX_DPS, GUIDE_PN_RATE_MAX_DPS);
    g->w_ref_yaw = -r_cmd;
    g->w10[1] = (int16_t)lroundf(-r_cmd * 10.0f);
    g->ay_cmd_mps2 = 0.0f;
    g->ay_cmd_mmps2 = 0;
#else
    float w_ref_pitch = GUIDE_KQ * k_los_pitch.x0 * r2d;
    g->w_ref_pitch = w_ref_pitch;
    g->w10[0] = (int16_t)lroundf(clampf(w_ref_pitch, -GUIDE_W_MAX_DPS, GUIDE_W_MAX_DPS) * 10.0f);
    float w_ref_yaw = -GUIDE_KQ * k_los_yaw.x0 * r2d;
    g->w_ref_yaw = w_ref_yaw;
    g->w10[1] = (int16_t)lroundf(clampf(w_ref_yaw, -GUIDE_W_MAX_DPS, GUIDE_W_MAX_DPS) * 10.0f);
    g->ay_cmd_mps2 = 0.0f;
    g->ay_cmd_mmps2 = 0;
#endif
    g->active = 1;
    return 1;
}
