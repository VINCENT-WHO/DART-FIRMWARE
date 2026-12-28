#ifndef DART_H750_GUIDE_ATTITUDE_H
#define DART_H750_GUIDE_ATTITUDE_H

#include "protocol.h"
#include "auto_record.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

/* H750 1 kHz 三轴四元数姿态估计 + 128 ms 环形历史缓存 + 水平惯性视线投影。
 * 坐标系与 F103/IMU 一致（+X 前、+Y 左、+Z 上，右手系；右转/右偏为正）。
 * - 就绪阶段（PREPARING/ARMED）利用近静止 128 样本窗口估计三轴陀螺零偏与重力初始滚转/俯仰；
 * - 触发确认后固定零偏与初始水平航向零点，以 1 kHz F103 IMU 样本实时递推单位四元数；
 * - 环形缓存按 H750 接收微秒时间戳索引，视觉帧处理完毕时按 (frame_us - exp_lead_us)
 *   反查历史姿态，避免把图像处理延迟带入惯性视线角，消除寄生姿态回路。
 * - 三角函数复用固件已链接的 sqrtf / atanf 加紧凑多项式 sin/cos，节省 H750 128 KB Flash。 */

#define GUIDE_ATT_RING_SIZE 128u /* 2 的幂；1 kHz 下覆盖最近 128 ms 历史姿态 */
#define GUIDE_ATT_STILL_SAMPLES 128u

#define GUIDE_ATT_PI      3.1415926535897932f
#define GUIDE_ATT_HALF_PI 1.5707963267948966f
#define GUIDE_ATT_TWO_PI  6.2831853071795865f

typedef struct {
    uint32_t rx_us;
    float q[4]; /* [w, x, y, z]，body -> horizontal world */
} guide_att_sample;

typedef struct {
    /* 静止标定（就绪期间更新，触发后冻结） */
    int32_t gyro_sum[3], accel_sum[3];
    uint32_t cal_last_f1_us;
    unsigned cal_count, cal_valid;
    float gyro_bias_rad[3];
    float init_q[4]; /* 重力对齐初始滚转/俯仰（水平航向=0） */

    /* 飞行递推状态 */
    unsigned running;
    float q[4];
    float yaw0_rad; /* 触发时刻水平机头航向（右正），用于归零相对航向 */
    uint32_t last_f1_us;
    unsigned have_prev;

    /* 128 ms 环形历史缓存 */
    guide_att_sample ring[GUIDE_ATT_RING_SIZE];
    unsigned head, count;
} guide_attitude;

/* 紧凑全 float32 精度 sincos（误差 < 3e-7），避免引入 libm 多余三角函数表占用 H750 Flash。 */
static inline void guide_att_sincos(float x, float *s_out, float *c_out)
{
    while (x > GUIDE_ATT_PI) x -= GUIDE_ATT_TWO_PI;
    while (x < -GUIDE_ATT_PI) x += GUIDE_ATT_TWO_PI;
    float sign_c = 1.0f;
    if (x > GUIDE_ATT_HALF_PI) {
        x = GUIDE_ATT_PI - x;
        sign_c = -1.0f;
    } else if (x < -GUIDE_ATT_HALF_PI) {
        x = -GUIDE_ATT_PI - x;
        sign_c = -1.0f;
    }
    int swap = 0;
    float sign_s = 1.0f;
    if (x < 0.0f) { x = -x; sign_s = -1.0f; }
    if (x > 0.7853981634f) {
        x = GUIDE_ATT_HALF_PI - x;
        swap = 1;
    }
    float x2 = x * x;
    float s = x * (1.0f - x2 * (1.0f / 6.0f) * (1.0f - x2 * 0.05f * (1.0f - x2 / 42.0f)));
    float c = 1.0f - x2 * 0.5f * (1.0f - x2 * (1.0f / 12.0f) * (1.0f - x2 / 30.0f * (1.0f - x2 / 56.0f)));
    if (swap) { float t = s; s = c; c = t; }
    *s_out = sign_s * s;
    *c_out = sign_c * c;
}

static inline float guide_att_atan2(float y, float x)
{
    if (x > 0.0f) return atanf(y / x);
    if (x < 0.0f) return atanf(y / x) + (y >= 0.0f ? GUIDE_ATT_PI : -GUIDE_ATT_PI);
    if (y > 0.0f) return GUIDE_ATT_HALF_PI;
    if (y < 0.0f) return -GUIDE_ATT_HALF_PI;
    return 0.0f;
}

static inline float guide_att_asin(float s)
{
    if (s >= 1.0f) return GUIDE_ATT_HALF_PI;
    if (s <= -1.0f) return -GUIDE_ATT_HALF_PI;
    return atanf(s / sqrtf(1.0f - s * s));
}

static inline int guide_att_still(const dart_imu *s)
{
    uint32_t norm2 = 0;
    for (unsigned i = 0; i < 3; ++i) {
        int32_t a = s->accel[i];
        norm2 += (uint32_t)(a * a);
        if (s->gyro[i] < -49 || s->gyro[i] > 49) return 0; /* < ~3 °/s */
    }
    return norm2 >= 1229u * 1229u && norm2 <= 1502u * 1502u; /* 0.9 ~ 1.1 g */
}

static inline void guide_att_qnorm(float q[4])
{
    float n2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (n2 <= 1e-12f) {
        q[0] = 1.0f; q[1] = q[2] = q[3] = 0.0f;
        return;
    }
    float inv = 1.0f / sqrtf(n2);
    q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
}

static inline void guide_att_qmul(const float a[4], const float b[4], float out[4])
{
    float w = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    float x = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    float y = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    float z = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
    out[0] = w; out[1] = x; out[2] = y; out[3] = z;
}

/* 由静止重力向量初始化 R_nb = Ry(theta) * Rx(phi)，航向 yaw=0。
 * 静止时加速度计测得 +g_up 在体轴的分量：[ax, ay, az] = R_bn * [0, 0, 1]^T
 * = [-sin(theta), cos(theta)*sin(phi), cos(theta)*cos(phi)]。 */
static inline void guide_att_from_gravity(float ax, float ay, float az, float q[4])
{
    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (norm < 1e-3f) {
        q[0] = 1.0f; q[1] = q[2] = q[3] = 0.0f;
        return;
    }
    float theta = -guide_att_asin(ax / norm);
    float phi = guide_att_atan2(ay, az);
    float sp, cp, sr, cr;
    guide_att_sincos(0.5f * theta, &sp, &cp);
    guide_att_sincos(0.5f * phi, &sr, &cr);
    q[0] = cp * cr;
    q[1] = cp * sr;
    q[2] = sp * cr;
    q[3] = -sp * sr;
    guide_att_qnorm(q);
}

static inline void guide_att_reset(guide_attitude *a)
{
    memset(a, 0, sizeof(*a));
    a->init_q[0] = 1.0f;
    a->q[0] = 1.0f;
}

static inline void guide_att_calibrate(guide_attitude *a, const dart_imu *s)
{
    if (!dart_imu_control_valid(s) || !guide_att_still(s)) {
        a->cal_count = 0;
        memset(a->gyro_sum, 0, sizeof(a->gyro_sum));
        memset(a->accel_sum, 0, sizeof(a->accel_sum));
        return;
    }
    if (a->cal_count && (uint32_t)(s->time_us - a->cal_last_f1_us) > DART_AUTO_MAX_SAMPLE_GAP_US) {
        a->cal_count = 0;
        memset(a->gyro_sum, 0, sizeof(a->gyro_sum));
        memset(a->accel_sum, 0, sizeof(a->accel_sum));
    }
    a->cal_last_f1_us = s->time_us;
    for (unsigned i = 0; i < 3; ++i) {
        a->gyro_sum[i] += s->gyro[i];
        a->accel_sum[i] += s->accel[i];
    }
    if (++a->cal_count == GUIDE_ATT_STILL_SAMPLES) {
        const float g_scale = (2000.0f / 32768.0f) * 0.0174532925f / (float)GUIDE_ATT_STILL_SAMPLES;
        for (unsigned i = 0; i < 3; ++i)
            a->gyro_bias_rad[i] = (float)a->gyro_sum[i] * g_scale;
        guide_att_from_gravity((float)a->accel_sum[0], (float)a->accel_sum[1],
                               (float)a->accel_sum[2], a->init_q);
        a->cal_valid = 1;
        a->cal_count = 0;
        memset(a->gyro_sum, 0, sizeof(a->gyro_sum));
        memset(a->accel_sum, 0, sizeof(a->accel_sum));
    }
}

static inline void guide_att_push(guide_attitude *a, uint32_t rx_us)
{
    a->ring[a->head].rx_us = rx_us;
    memcpy(a->ring[a->head].q, a->q, sizeof(a->q));
    a->head = (a->head + 1u) & (GUIDE_ATT_RING_SIZE - 1u);
    if (a->count < GUIDE_ATT_RING_SIZE) a->count++;
}

static inline float guide_att_heading_right_rad(const float q[4])
{
    /* Body +X in world frame = column 0 of R_nb: [1-2(y^2+z^2), 2(xy+wz), 2(xz-wy)] */
    float r00 = 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]);
    float r10 = 2.0f * (q[1]*q[2] + q[0]*q[3]);
    return guide_att_atan2(-r10, r00);
}

/* 触发确认时调用：冻结零偏，从重力对齐初姿建立参考零点。 */
static inline void guide_att_start(guide_attitude *a, const dart_imu *trigger_imu, uint32_t rx_us)
{
    memcpy(a->q, a->init_q, sizeof(a->q));
    a->yaw0_rad = guide_att_heading_right_rad(a->q);
    a->last_f1_us = trigger_imu->time_us;
    a->have_prev = dart_imu_control_valid(trigger_imu) ? 1u : 0u;
    a->head = 0;
    a->count = 0;
    a->running = 1;
    guide_att_push(a, rx_us);
}

static inline void guide_att_step(guide_attitude *a, const dart_imu *s, uint32_t rx_us)
{
    if (!a->running) return;
    if (!dart_imu_control_valid(s)) {
        a->have_prev = 0;
        return;
    }
    uint32_t dt_us = s->time_us - a->last_f1_us;
    if (a->have_prev && dt_us > 0u && dt_us <= DART_AUTO_MAX_SAMPLE_GAP_US) {
        const float raw2rad = (2000.0f / 32768.0f) * 0.0174532925f;
        float dt = (float)dt_us * 1e-6f;
        float dx = ((float)s->gyro[0] * raw2rad - a->gyro_bias_rad[0]) * dt;
        float dy = ((float)s->gyro[1] * raw2rad - a->gyro_bias_rad[1]) * dt;
        float dz = ((float)s->gyro[2] * raw2rad - a->gyro_bias_rad[2]) * dt;
        /* 1 kHz 步长极小（|θ| < 0.09 rad），三项泰勒展开精度优于 1e-11。 */
        float th2 = dx*dx + dy*dy + dz*dz;
        float half_th2 = 0.25f * th2;
        float cw = 1.0f - half_th2 * (0.5f - half_th2 * (1.0f / 24.0f));
        float sc = 0.5f * (1.0f - half_th2 * ((1.0f / 6.0f) - half_th2 * (1.0f / 120.0f)));
        float dq[4] = { cw, sc * dx, sc * dy, sc * dz };
        float next[4];
        guide_att_qmul(a->q, dq, next);
        guide_att_qnorm(next);
        memcpy(a->q, next, sizeof(a->q));
    }
    a->last_f1_us = s->time_us;
    a->have_prev = 1;
    guide_att_push(a, rx_us);
}

/* 按 H750 微秒时间戳反查历史姿态（带 NLERP 线性插值）。返回 1 表示命中有效缓存。 */
static inline int guide_att_lookup(const guide_attitude *a, uint32_t target_us, float q_out[4])
{
    if (!a->running || a->count == 0u) {
        q_out[0] = 1.0f; q_out[1] = q_out[2] = q_out[3] = 0.0f;
        return 0;
    }
    unsigned newest_idx = (a->head + GUIDE_ATT_RING_SIZE - 1u) & (GUIDE_ATT_RING_SIZE - 1u);
    unsigned oldest_idx = (a->head + GUIDE_ATT_RING_SIZE - a->count) & (GUIDE_ATT_RING_SIZE - 1u);

    if ((int32_t)(target_us - a->ring[newest_idx].rx_us) >= 0) {
        memcpy(q_out, a->ring[newest_idx].q, 4u * sizeof(float));
        return 1;
    }
    if ((int32_t)(target_us - a->ring[oldest_idx].rx_us) <= 0) {
        memcpy(q_out, a->ring[oldest_idx].q, 4u * sizeof(float));
        return 1;
    }

    /* 从最新向旧扫描（目标通常在最近 10~40 ms 内），找到 bracketing 对 [prev, curr]。 */
    unsigned idx = newest_idx;
    for (unsigned step = 1; step < a->count; ++step) {
        unsigned prev = (idx + GUIDE_ATT_RING_SIZE - 1u) & (GUIDE_ATT_RING_SIZE - 1u);
        uint32_t t0 = a->ring[prev].rx_us;
        uint32_t t1 = a->ring[idx].rx_us;
        if ((int32_t)(target_us - t0) >= 0 && (int32_t)(t1 - target_us) >= 0) {
            uint32_t span = t1 - t0;
            float f = span ? (float)(target_us - t0) / (float)span : 0.0f;
            const float *q0 = a->ring[prev].q;
            const float *q1 = a->ring[idx].q;
            float dot = q0[0]*q1[0] + q0[1]*q1[1] + q0[2]*q1[2] + q0[3]*q1[3];
            float sgn = dot < 0.0f ? -1.0f : 1.0f;
            for (unsigned k = 0; k < 4; ++k)
                q_out[k] = q0[k] * (1.0f - f) + q1[k] * (sgn * f);
            guide_att_qnorm(q_out);
            return 1;
        }
        idx = prev;
    }
    memcpy(q_out, a->ring[newest_idx].q, 4u * sizeof(float));
    return 1;
}

/* 将相机视线角 (yaw_cam 右正, pitch_cam 上正) 按安装下倾角 cam_tilt_deg 与三轴姿态 q
 * 投影到世界系，输出右正水平机头航向、水平惯性视线方位与世界系惯性高低视线角（上正，度）。 */
static inline void guide_att_project_los_3d_deg(const guide_attitude *a, const float q[4],
                                                float yaw_cam_deg, float pitch_cam_deg,
                                                float cam_tilt_deg,
                                                float *head_right_deg, float *los_right_deg,
                                                float *los_el_up_deg)
{
    const float d2r = 0.0174532925f;
    const float r2d = 57.2957795f;
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float r00 = 1.0f - 2.0f * (y*y + z*z);
    float r01 = 2.0f * (x*y - w*z);
    float r02 = 2.0f * (x*z + w*y);
    float r10 = 2.0f * (x*y + w*z);
    float r11 = 1.0f - 2.0f * (x*x + z*z);
    float r12 = 2.0f * (y*z - w*x);
    float r20 = 2.0f * (x*z - w*y);
    float r21 = 2.0f * (y*z + w*x);
    float r22 = 1.0f - 2.0f * (x*x + y*y);

    float head_rad = guide_att_atan2(-r10, r00) - a->yaw0_rad;
    if (head_rad > GUIDE_ATT_PI) head_rad -= GUIDE_ATT_TWO_PI;
    else if (head_rad < -GUIDE_ATT_PI) head_rad += GUIDE_ATT_TWO_PI;
    if (head_right_deg) *head_right_deg = head_rad * r2d;

    /* 相机系射线 [+Xc前, +Yc左, +Zc上] = [1, -tan(yaw_cam), +tan(pitch_cam)] */
    float sy, cy, sp, cp, st, ct;
    guide_att_sincos(yaw_cam_deg * d2r, &sy, &cy);
    guide_att_sincos(pitch_cam_deg * d2r, &sp, &cp);
    guide_att_sincos(cam_tilt_deg * d2r, &st, &ct);
    float vc_x = 1.0f;
    float vc_y = (cy > 1e-4f || cy < -1e-4f) ? -(sy / cy) : 0.0f;
    float vc_z = (cp > 1e-4f || cp < -1e-4f) ?  (sp / cp) : 0.0f;
    /* 相机绕体轴 +Y 向下安装倾角 cam_tilt_deg：v_body = Ry(+tilt) * v_cam */
    float vb_x = ct * vc_x + st * vc_z;
    float vb_y = vc_y;
    float vb_z = -st * vc_x + ct * vc_z;

    float vw_x = r00 * vb_x + r01 * vb_y + r02 * vb_z;
    float vw_y = r10 * vb_x + r11 * vb_y + r12 * vb_z;
    float vw_z = r20 * vb_x + r21 * vb_y + r22 * vb_z;
    float los_rad = guide_att_atan2(-vw_y, vw_x) - a->yaw0_rad;
    if (los_rad > GUIDE_ATT_PI) los_rad -= GUIDE_ATT_TWO_PI;
    else if (los_rad < -GUIDE_ATT_PI) los_rad += GUIDE_ATT_TWO_PI;
    if (los_right_deg) *los_right_deg = los_rad * r2d;
    if (los_el_up_deg) {
        float vw_h = sqrtf(vw_x * vw_x + vw_y * vw_y);
        *los_el_up_deg = guide_att_atan2(vw_z, vw_h) * r2d;
    }
}

static inline void guide_att_project_los_deg(const guide_attitude *a, const float q[4],
                                             float yaw_cam_deg, float pitch_cam_deg,
                                             float cam_tilt_deg,
                                             float *head_right_deg, float *los_right_deg)
{
    guide_att_project_los_3d_deg(a, q, yaw_cam_deg, pitch_cam_deg, cam_tilt_deg,
                                 head_right_deg, los_right_deg, NULL);
}

#endif
