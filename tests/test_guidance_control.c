/* 视线角、导引卡尔曼、方案 A 过载 PN 与 F103 控制/混控算法主机单元测试。 */
#include "vision_los.h"
#include "guidance.h"
#include "guide_attitude.h"
#include "control_mode.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_vision_los(void)
{
    float yaw = 99.0f, pitch = 99.0f;
    /* DART_VIDEO_ROTATE_180=1 时，光心应同步旋转至 (319-cx, 239-cy)。 */
    dart_los_deg(DART_LOS_CX, DART_LOS_CY, &yaw, &pitch);
    assert(fabsf(yaw) < 1e-4f);
    assert(fabsf(pitch) < 1e-4f);

    /* 验证旋转后中心点与未旋转中心点的显著差异（约 3.46°）。 */
#if DART_VIDEO_ROTATE_180
    dart_los_deg(DART_CAM_CX, DART_CAM_CY, &yaw, &pitch);
    assert(yaw > 3.0f && yaw < 4.0f);
#endif

    /* 右偏 (+u) 得正 yaw，上偏 (-v) 得正 pitch。 */
    dart_los_deg(DART_LOS_CX + DART_CAM_FX, DART_LOS_CY - DART_CAM_FY, &yaw, &pitch);
    assert(fabsf(yaw - 45.0f) < 0.01f);
    assert(fabsf(pitch - 45.0f) < 0.01f);

    /* 亚像素输入应平滑变化，不被截断为整数。 */
    float y0 = 0.0f, y1 = 0.0f, p0 = 0.0f;
    dart_los_deg(DART_LOS_CX + 10.0f, DART_LOS_CY, &y0, &p0);
    dart_los_deg(DART_LOS_CX + 10.5f, DART_LOS_CY, &y1, &p0);
    assert(y1 - y0 > 0.05f && y1 - y0 < 0.15f);
}

static void test_guidance_kf_and_range(void)
{
    guide_state g;
    guide_reset(&g);

    /* 视觉门限前完全不滤波；门限到接管之间只预热，不输出指令。 */
    g.found = 1;
    g.yaw_deg = -20.0f;
    g.pitch_deg = GUIDE_CAM_TILT_DEG;
    g.area_px2 = 100.0f;
    g.dt_us = 25000u;
    uint32_t start = guide_vision_start_us(1);
    assert(guide_vision_start_us(0) == 0u);
    assert(start + 100000u == GUIDE_START_US);
    if (start) {
        g.since_trigger_us = start - 1u;
        assert(!guide_step(&g) && !g.active && g.range_m == 0.0f);
    }
    g.since_trigger_us = start;
    g.yaw_deg = 0.0f;
    g.area_px2 = 10.0f;
    assert(guide_step(&g) == 0 && g.active == 0);
    assert(g.los_rate_yaw == 0.0f);

    /* 首次有效面积应立即置位距离估计，而非从 0 m 爬坡，且径向速度无虚假尖峰。 */
    float expected_r = powf(GUIDE_K_A / 10.0f, 1.0f / GUIDE_P_R);
    assert(fabsf(g.range_m - expected_r) < 0.05f);
    assert(fabsf(g.vc_mps) < 0.5f);

    /* 40 Hz，含首帧共 4 帧；下一帧刚好到达接管门限。 */
    for (int i = 0; i < 3; ++i) {
        g.since_trigger_us += 25000u;
        assert(guide_step(&g) == 0);
    }

    /* 进入导引接管，输入 +10° 偏航与俯仰阶跃（40 Hz，4 帧 = 100 ms）。 */
    g.since_trigger_us += g.dt_us;
    assert(g.since_trigger_us == GUIDE_START_US);
    g.yaw_deg = 10.0f;
    g.pitch_deg = GUIDE_CAM_TILT_DEG + 10.0f;
    for (int i = 0; i < 4; ++i) {
        assert(guide_step(&g) == 1 && g.active == 1);
        g.since_trigger_us += 25000u;
    }
#if GUIDE_YAW_MODE == 0
    /* 追踪模式按阶跃目标归一化，避免把滤波响应测试绑定在某个外环增益上。 */
    float response = g.w_ref_pitch / (GUIDE_KQ * (g.pitch_deg - GUIDE_CAM_TILT_DEG));
    assert(response > 0.8f && response < 1.3f);
    assert(g.w10[0] == lroundf(fmaxf(fminf(g.w_ref_pitch, GUIDE_W_MAX_DPS), -GUIDE_W_MAX_DPS) * 10.0f));
#else
    /* PN 模式：未到 GUIDE_PITCH_START_US 时俯仰保持静默；10° 突变经 3 帧残差拒收后在第 3 帧重锚至 10°。 */
    if (g.since_trigger_us - 25000u < GUIDE_PITCH_START_US)
        assert(g.w_ref_pitch == 0.0f && g.w10[0] == 0);
    assert(fabsf(g.lam_hat_deg - 10.0f) < 0.5f);
#endif

    /* 保持窗口结束后释放俯仰和偏航。 */
    int16_t held_wp = g.w10[0];
    g.found = 0;
    for (int i = 0; i < 10; ++i) { /* 250 ms */
        assert(guide_step(&g) == 1);
        assert(!g.release);
#if GUIDE_YAW_MODE == 0
        assert(g.w10[0] == held_wp);
#else
        (void)held_wp;
        if (g.since_trigger_us < GUIDE_PITCH_START_US) assert(g.w10[0] == 0);
#endif
        g.since_trigger_us += 25000u;
    }
    for (int i = 0; i < 4; ++i) {  /* 累计 350 ms > 300 ms */
        assert(guide_step(&g) == 1);
        g.since_trigger_us += 25000u;
    }
    assert(g.release && g.w10[0] == 0 && g.w10[1] == 0);
}

static void test_guidance_gain_and_limit(void)
{
    /* 每次从首个有效观测开始，单独检查两轴比例、符号及下发限幅。 */
    const float angles[] = {-20.0f, -5.0f, 5.0f, 20.0f};
    for (unsigned i = 0; i < sizeof angles / sizeof angles[0]; ++i) {
        guide_state g;
        guide_reset(&g);
        g.found = 1;
        g.dt_us = 20000u;
        g.since_trigger_us = GUIDE_START_US;
        g.pitch_deg = GUIDE_CAM_TILT_DEG + angles[i];
        g.yaw_deg = angles[i];
        assert(guide_step(&g));
#if GUIDE_YAW_MODE == 0
        float rate = fminf(fabsf(angles[i]) * GUIDE_KQ, GUIDE_W_MAX_DPS);
        assert(g.w10[0] == lroundf(copysignf(rate, angles[i]) * 10.0f));
        assert(g.w10[1] == -g.w10[0]);
#elif GUIDE_YAW_MODE == 2
        /* 方案 B：首帧尚未初始化视线角速率且未到 1.30 s，两轴指令均为 0。 */
        assert(g.w10[0] == 0);
        assert(g.w10[1] == 0);
#else
        /* 方案 A：俯仰 1.30 s 前静默，偏航首帧速率为 0。 */
        assert(g.w10[0] == 0);
        assert(g.ay_cmd_mmps2 == 0);
#endif
    }
}

static void test_f103_control_math(void)
{
    /* BMI088 ±2000 °/s 换算到 0.1 °/s。 */
    assert(f103_gyro_raw_to_dps10(16384) == 10000);
    assert(f103_gyro_raw_to_dps10(-16384) == -10000);
    assert(f103_gyro_raw_to_dps10(32767) == 19999);

    /* 分配矩阵符号、正交性与零滚转耦合不变量：
     * 抬头俯仰 [+, +, -, -]（ch1/ch2 正、ch3/ch4 负，四片同向上），偏航 [-, +, +, -]。 */
    assert(f103_guide_bq(0u, 0u) > 0 && f103_guide_bq(1u, 0u) > 0 &&
           f103_guide_bq(2u, 0u) < 0 && f103_guide_bq(3u, 0u) < 0);
    assert(f103_guide_bq(0u, 1u) < 0 && f103_guide_bq(1u, 1u) > 0 &&
           f103_guide_bq(2u, 1u) > 0 && f103_guide_bq(3u, 1u) < 0);
    int64_t sum_p = 0, sum_y = 0, dot_py = 0;
    for (unsigned i = 0; i < 4u; ++i) {
        int32_t bp = f103_guide_bq(i, 0u);
        int32_t by = f103_guide_bq(i, 1u);
        sum_p += bp;
        sum_y += by;
        dot_py += (int64_t)bp * by;
    }
    assert(sum_p == 0);
    assert(sum_y == 0);
    assert(dot_py == 0);

    /* 纯俯仰/纯偏航导引分配：斜率限幅、饱和限幅且四路和为 0。 */
    int32_t out[4] = {0, 0, 0, 0};
    f103_guide_alloc_step(2000, 0, 0, out);
    for (unsigned i = 0; i < 4u; ++i) {
        assert(out[i] == F103_GUIDE_SLEW_US || out[i] == -F103_GUIDE_SLEW_US);
    }
    assert(out[0] + out[1] + out[2] + out[3] == 0);

    for (int step = 0; step < 100; ++step) {
        f103_guide_alloc_step(2000, 0, 0, out);
    }
    for (unsigned i = 0; i < 4u; ++i) {
        assert(out[i] <= F103_GUIDE_MAX_US && out[i] >= -F103_GUIDE_MAX_US);
    }
    assert(out[0] + out[1] + out[2] + out[3] == 0);

    /* 偏航阻尼低通无死区且正负严格对称，左转产生正右转阻尼、右转产生负右转阻尼。 */
    f103_yaw_damp_state yd_pos = {0}, yd_neg = {0};
    for (unsigned t = 0; t < 200u; ++t) {
        f103_yaw_damp_step(&yd_pos, 3, F103_YAW_DAMP_KD_Q8, F103_YAW_DAMP_LIMIT_US, F103_GUIDE_SIGN_YAW);
        f103_yaw_damp_step(&yd_neg, -3, F103_YAW_DAMP_KD_Q8, F103_YAW_DAMP_LIMIT_US, F103_GUIDE_SIGN_YAW);
    }
    assert(yd_pos.lp == 3 && yd_neg.lp == -3);
    assert(yd_pos.slow == 3 && yd_neg.slow == -3);
    assert(yd_pos.offset == -yd_neg.offset);
    f103_yaw_damp_state yd_big = {0};
    for (unsigned t = 0; t < 200u; ++t)
        f103_yaw_damp_step(&yd_big, 1000, 230, 120, 1); /* +100 °/s -> +90 µs */
    assert(yd_big.lp == 1000 && yd_big.offset == 90);
    for (unsigned t = 0; t < 200u; ++t)
        f103_yaw_damp_step(&yd_big, 2000, 230, 120, 1); /* +200 °/s -> 限幅 +120 µs */
    assert(yd_big.offset == 120);

    /* 偏航姿态闭环（角度 + 速率 + 角加速度 + 积分）标度、对称性与抗饱和检查。 */
    f103_yaw_damp_state yh_p = {0}, yh_n = {0};
    assert(f103_yaw_hold_step(&yh_p, 0, 5000, 0, 0, 3072, 0, 0, 0, 150, 1) == 60);  /* +5° * 12 = +60 µs */
    assert(f103_yaw_hold_step(&yh_n, 0, -5000, 0, 0, 3072, 0, 0, 0, 150, 1) == -60);
    /* 1° 持续 1000 ms，Ki=35 -> 积分项精确输出 +35 µs；继续积分受 ±80 µs 独立限幅保护。 */
    f103_yaw_damp_state yh_i = {0};
    for (unsigned t = 0; t < 1000u; ++t)
        f103_yaw_hold_step(&yh_i, 0, 1000, 0, 0, 0, 560, 1, 80, 150, 1);
    assert(yh_i.int_us == 35 && yh_i.offset == 35);
    for (unsigned t = 0; t < 4000u; ++t)
        f103_yaw_hold_step(&yh_i, 0, 1000, 0, 0, 0, 560, 1, 80, 150, 1);
    assert(yh_i.int_us == 80 && yh_i.offset == 80);
    /* 角加速度项标度：100 °/s² 恒定斜坡，acc_kd_q8=256 -> 约 +100 µs。 */
    f103_yaw_damp_state yh_a = {0};
    int32_t u_ya = 0;
    for (unsigned t = 0; t < 200u; ++t)
        u_ya = f103_yaw_hold_step(&yh_a, (int32_t)t, 0, 0, 256, 0, 0, 0, 0, 500, 1);
    assert(u_ya >= 90 && u_ya <= 110);

    /* 滚转低通无死区且正负严格对称（此前 +3 在右移截断下永远卡在 0）。 */
    f103_roll_state pos = {0}, neg = {0};
    for (unsigned t = 0; t < 200u; ++t) {
        f103_roll_step(&pos, 3, 0, F103_ROLL_KP_Q4, F103_ROLL_KD_Q8, F103_ROLL_ANGLE_KP_Q8,
                       F103_ROLL_LIMIT_US, F103_ROLL_SIGN);
        f103_roll_step(&neg, -3, 0, F103_ROLL_KP_Q4, F103_ROLL_KD_Q8, F103_ROLL_ANGLE_KP_Q8,
                       F103_ROLL_LIMIT_US, F103_ROLL_SIGN);
    }
    assert(pos.lp == 3 && neg.lp == -3);
    assert(pos.slow == 3 && neg.slow == -3);
    assert(pos.offset == -neg.offset);

    /* 角度与角速度反向时应能相互抵消，验证两种标度和共享阻尼。 */
    f103_roll_state pd = {0};
    assert(f103_roll_step(&pd, 0, 10000, 8, 0, 512, 225, 1) == 20);
    assert(f103_roll_step(&pd, 0, -10000, 8, 0, 512, 225, 1) == -20);
    for (unsigned t = 0; t < 100u; ++t)
        f103_roll_step(&pd, -400, 10000, 8, 0, 512, 225, 1);
    assert(pd.offset == 0);

    /* 速率环 D 项标度：恒定角加速度 100 °/s²（每 ms 加 1 个 0.1°/s），kd_q8=256。
     * 稳态时 acc≈1000（0.1°/s²），仅角加速度项输出应接近 100 µs。 */
    f103_roll_state ramp = {0};
    int32_t u_d = 0;
    for (unsigned t = 0; t < 200u; ++t) {
        u_d = f103_roll_step(&ramp, (int32_t)t, 0u, 0, 256, 0, 500, 1);
    }
    assert(u_d >= 90 && u_d <= 110);
}

static void test_roll_mix(void)
{
    for (int sign=-1; sign<=1; sign+=2) {
        int32_t out[4]={0}, reference[4]={0};
        for (int i=0; i<100; ++i) {
            f103_guide_alloc_step(600,-250,sign*40,out);
            f103_guide_alloc_step(600,-250,0,reference);
        }
        /* 有余量时两轴差模保持不变，滚转仅改变均值。 */
        for (int i=0; i<4; ++i) assert(out[i] == reference[i]+sign*40);
        assert(reference[0] > reference[1] && reference[1] > 0);
        assert(reference[0]==-reference[2] && reference[1]==-reference[3]);

        /* 行程不足时优先保留偏航/导引差模，剩余余量留给滚转共模。 */
        for (int i=0; i<100; ++i) f103_mix_step(sign*125, 150, -150, 225, 5, out);
        assert(out[0]==sign*75+150 && out[2]==sign*75-150);
        assert(out[1]==sign*75-150 && out[3]==sign*75+150);
        /* 导引超出总限幅时按同一比例缩放到限幅，滚转共模让出至 0。 */
        for (int i=0; i<100; ++i) f103_mix_step(sign*125, 300, -150, 225, 5, out);
        assert(out[0]==225 && out[2]==-225);
        assert(out[1]==-112 && out[3]==112);
        /* 从满额滚转起步，即便滚转仍满额请求，偏航需求也能以 step=1 稳定夺回全部行程。 */
        for (int i=0; i<4; ++i) out[i] = sign*225;
        for (int i=0; i<500; ++i) f103_mix_step(sign*225, 225, -225, 225, 1, out);
        assert(out[0]==225 && out[2]==-225 && out[1]==-225 && out[3]==225);
    }

    /* 独立配置的纯滚转上限大于混控上限时，禁止切入瞬间跳变。 */
    int32_t out[4]={300,300,300,300};
    for (int i=0; i<15; ++i) {
        f103_mix_step(300, 175, 92, 225, 5, out);
        for (int j=0; j<4; ++j) assert(out[j]==300-5*(i+1));
    }
    /* 拨动滚转指令不能让过期的导引差模永久保留。 */
    int32_t release[4]={225,-120,-225,120};
    for (int i=0; i<75; ++i)
        f103_mix_step(i%2 ? 225 : -225, 0, 0, 225, 5, release);
    for (int i=1; i<4; ++i) assert(release[i]==release[0]);

    /* 滚转优先混控器：优先保留滚转共模，差模仅使用剩余行程，且拨动滚转不能锁死过期差模。 */
    for (int sign=-1; sign<=1; sign+=2) {
        int32_t rp[4]={0};
        for (int i=0; i<100; ++i) f103_mix_roll_priority_step(sign*150, 120, -120, 225, 5, rp);
        assert(rp[0]==sign*150+75 && rp[2]==sign*150-75);
        assert(rp[1]==sign*150-75 && rp[3]==sign*150+75);
        for (int i=0; i<100; ++i) f103_mix_roll_priority_step(sign*225, 120, -120, 225, 5, rp);
        for (int i=0; i<4; ++i) assert(rp[i]==sign*225);
    }
    int32_t rp_rel[4]={225,-120,-225,120};
    for (int i=0; i<100; ++i)
        f103_mix_roll_priority_step(i%2 ? 225 : -225, 0, 0, 225, 5, rp_rel);
    for (int i=1; i<4; ++i) assert(rp_rel[i]==rp_rel[0]);
}

static void test_pn_attitude_and_observer(void)
{
    /* 1) 三轴姿态估计、128 ms 环形缓存反查与 10° 相机下倾水平投影 */
    guide_attitude att;
    guide_att_reset(&att);
    dart_imu s = {0};
    s.flags = IMU_GYRO_VALID | IMU_ACCEL_VALID;
    /* 静止 30° 仰角 + 0° 滚转：ax = +0.5 g (683), ay = 0, az = +0.866 g (1182) */
    s.accel[0] = 683; s.accel[1] = 0; s.accel[2] = 1182;
    for (unsigned i = 0; i < GUIDE_ATT_STILL_SAMPLES; ++i) {
        s.time_us = i * 1000u;
        guide_att_calibrate(&att, &s);
    }
    assert(att.cal_valid);
    guide_att_start(&att, &s, 1000000u);
    /* 模拟绕体轴 -Z（右转）20 °/s 持续 100 ms（同时体轴已仰起 30°，水平航向速率为 20/cos(30°)） */
    int16_t gz_raw = (int16_t)lroundf(-20.0f * 32768.0f / 2000.0f);
    for (unsigned ms = 1; ms <= 100; ++ms) {
        s.time_us = GUIDE_ATT_STILL_SAMPLES * 1000u + ms * 1000u;
        s.gyro[2] = gz_raw;
        guide_att_step(&att, &s, 1000000u + ms * 1000u);
    }
    /* 反查 50 ms 处的历史姿态，验证时间对齐插值而非使用当前 100 ms 航向 */
    float q50[4], q100[4];
    assert(guide_att_lookup(&att, 1050000u, q50));
    assert(guide_att_lookup(&att, 1100000u, q100));
    float head50 = 0.0f, los50 = 0.0f, head100 = 0.0f, los100 = 0.0f;
    guide_att_project_los_deg(&att, q50, 0.0f, GUIDE_CAM_TILT_DEG, GUIDE_CAM_TILT_DEG, &head50, &los50);
    guide_att_project_los_deg(&att, q100, 0.0f, GUIDE_CAM_TILT_DEG, GUIDE_CAM_TILT_DEG, &head100, &los100);
    assert(head50 > 1.0f && head50 < 1.3f);   /* 50 ms * 20/cos(30°) ≈ 1.155° */
    assert(head100 > 2.1f && head100 < 2.5f); /* 100 ms * 20/cos(30°) ≈ 2.31° */
    assert(fabsf(los50 - head50) < 0.05f);    /* 目标在体轴正前方，水平投影与机头一致 */

    /* 2) 变步长 KF2 观测器：等速率 +15 °/s 视线角（含 40 ms 丢帧间隔）收敛、短丢帧不衰减、野值拒收与末段冻结 */
    guide_state g;
    guide_reset(&g);
    g.los_inertial_valid = 1;
    g.pitch_deg = GUIDE_CAM_TILT_DEG;
    g.area_px2 = 20.0f;
    uint32_t t_us = guide_vision_start_us(1);
    for (int k = 0; k < 25; ++k) {
        int drop = (k == 8 || k == 14); /* 模拟随机单帧丢帧（40 ms 步长） */
        float ld_prev = g.lam_dot_hat_dps;
        g.found = !drop;
        g.dt_us = 20000u;
        g.since_trigger_us = t_us;
        float t_s = (float)(t_us - guide_vision_start_us(1)) * 1e-6f;
        g.los_horiz_deg = 2.0f + 15.0f * t_s;
        g.yaw_deg = 0.0f; /* 即使相机右偏为 0（绿灯在光心），惯性视线仍以 +15 °/s 右转 */
        int out_valid = guide_step(&g);
        if (t_us >= GUIDE_START_US) assert(out_valid && g.active && !g.release);
        if (drop) assert(fabsf(g.lam_dot_hat_dps - ld_prev) < 1e-5f); /* 短丢帧保持不衰减 */
        t_us += 20000u;
    }
    /* 15 °/s 视线率：应稳定收敛，方案 B 下 r_cmd = 4.5*15 = +67.5 °/s（左正 w10[1] = -675），方案 A 下 ay_cmd 限幅 +3.5 m/s² */
    assert(fabsf(g.lam_dot_hat_dps - 15.0f) < 0.2f);
#if GUIDE_YAW_MODE == 1
    assert(fabsf(g.ay_cmd_mps2 - GUIDE_PN_AY_MAX_MPS2) < 1e-3f);
    assert(g.ay_cmd_mmps2 == 3500);
#elif GUIDE_YAW_MODE == 2
    assert(fabsf(g.w_ref_yaw - (-GUIDE_PN_RATE_N * g.lam_dot_hat_dps)) < 1e-3f);
    assert(g.w10[1] == lroundf(-GUIDE_PN_RATE_N * g.lam_dot_hat_dps * 10.0f));
    assert(g.ay_cmd_mmps2 == 0 && !g.use_pn);
#endif

    /* 单帧 20° 野值应被残差门限拦截，不破坏 λ̇_hat，且下一正常帧仍可精确续接 */
    float ld_before = g.lam_dot_hat_dps;
    g.found = 1;
    g.dt_us = 20000u;
    g.since_trigger_us = t_us;
    g.los_horiz_deg = g.lam_hat_deg + 20.0f;
    assert(guide_step(&g));
    assert(g.pn_rejected == 1);
    assert(fabsf(g.lam_dot_hat_dps - ld_before) < 1e-4f);
    t_us += 20000u;
    g.since_trigger_us = t_us;
    g.los_horiz_deg = 2.0f + 15.0f * ((float)(t_us - guide_vision_start_us(1)) * 1e-6f);
    assert(guide_step(&g) && g.pn_rejected == 0);
    assert(fabsf(g.lam_dot_hat_dps - 15.0f) < 0.3f);

    /* 2b) 加速视线率斜坡跟踪（200 °/s²）：50 Hz 与 25 Hz 丢帧下的滞后均应保持低位（< 45 ms） */
    for (int step_ms = 20; step_ms <= 40; step_ms += 20) {
        guide_state gr;
        guide_reset(&gr);
        gr.los_inertial_valid = 1;
        gr.found = 1;
        gr.pitch_deg = GUIDE_CAM_TILT_DEG;
        gr.area_px2 = 20.0f;
        uint32_t ts = guide_vision_start_us(1);
        float last_t = 0.0f;
        for (int k = 0; k < (step_ms == 20 ? 35 : 18); ++k) {
            last_t = (float)(ts - guide_vision_start_us(1)) * 1e-6f;
            gr.dt_us = (uint32_t)step_ms * 1000u;
            gr.since_trigger_us = ts;
            gr.los_horiz_deg = 100.0f * last_t * last_t; /* λ̇ = 200·t, λ̈ = 200 °/s² */
            guide_step(&gr);
            ts += (uint32_t)step_ms * 1000u;
        }
        float true_rate = 200.0f * last_t;
        float eff_lag_ms = (true_rate - gr.lam_dot_hat_dps) / 200.0f * 1000.0f;
        assert(eff_lag_ms > 15.0f && eff_lag_ms < 45.0f);
    }

    /* 近距面积阈值触发末段冻结并锁存（即使后续面积回落或位置跳变也保持 λ̇_hat 不变） */
    g.since_trigger_us = t_us + 20000u;
    g.area_px2 = GUIDE_PN_FREEZE_AREA_PX2 + 10.0f;
    g.los_horiz_deg = g.lam_hat_deg + 1.0f;
    assert(guide_step(&g));
    assert(g.pn_frozen == 1 && g.ab_state == GUIDE_AB_FROZEN);
    float ld_frozen = g.lam_dot_hat_dps;
    g.since_trigger_us += 20000u;
    g.area_px2 = 40.0f; /* 边缘裁切导致面积变小，也不应解冻 */
    g.los_horiz_deg = g.lam_hat_deg + 5.0f;
    assert(guide_step(&g));
    assert(g.pn_frozen == 1 && fabsf(g.lam_dot_hat_dps - ld_frozen) < 1e-5f);

    /* 3) 3D 高低惯性视线投影 + 1.30 s 重力补偿俯仰 PN-Rate 验证 */
    {
        float h_deg = 0.0f, az_deg = 0.0f, el_deg = 0.0f;
        float q_id[4] = {1.0f, 0.0f, 0.0f, 0.0f};
        guide_attitude a0;
        guide_att_reset(&a0);
        /* 水平零姿、相机下倾 10°、相机内 pitch=+10° 时，世界高低视线角应恰好 0°。 */
        guide_att_project_los_3d_deg(&a0, q_id, 0.0f, 10.0f, 10.0f, &h_deg, &az_deg, &el_deg);
        assert(fabsf(el_deg) < 0.05f && fabsf(az_deg) < 0.05f);
        /* 相机内 pitch=0°（沿光轴）且下倾 10° 时，世界高低视线角应为 -10°。 */
        guide_att_project_los_3d_deg(&a0, q_id, 0.0f, 0.0f, 10.0f, &h_deg, &az_deg, &el_deg);
        assert(fabsf(el_deg - (-10.0f)) < 0.05f);

        /* 俯仰重力补偿 PN-Rate：
         *   - 1.30 s 前始终 w_ref_pitch == 0（即使 KF2 已同步预热）；
         *   - 1.30 s 后，当 λ̇_el == -g·cos(-30°)/(2·13.5) ≈ -18.0 °/s（无垂偏弹道抛物线）且 el=-30° 时，
         *     q_cmd 应恰好等于自然弹道低头率 -36.0 °/s（不额外抢舵）；
         *   - 偏高（λ̇_el = -28 °/s）输出更强低头（<-120 °/s），偏低（λ̇_el = -5 °/s）输出抬头（>+80 °/s）。 */
        const float ld_ballistic = -(9.80665f * cosf(-30.0f * 0.0174532925f) / (2.0f * GUIDE_PN_PITCH_V0_MPS)) * 57.2957795f;
        guide_state gp;
        guide_reset(&gp);
        gp.los_inertial_valid = 1;
        gp.found = 1;
        gp.area_px2 = 20.0f;
        uint32_t tp = guide_vision_start_us(1);
        for (int k = 0; k < 35; ++k) {
            float t_s = (float)(tp - guide_vision_start_us(1)) * 1e-6f;
            gp.dt_us = 20000u;
            gp.since_trigger_us = tp;
            gp.los_horiz_deg = 0.0f;
            gp.los_el_deg = -30.0f + ld_ballistic * (t_s - 0.68f);
            guide_step(&gp);
            if (tp < GUIDE_PITCH_START_US) assert(gp.w10[0] == 0 && fabsf(gp.w_ref_pitch) < 1e-5f);
            tp += 20000u;
        }
        assert(fabsf(gp.w_ref_pitch - (2.0f * ld_ballistic)) < 0.5f);

        /* 偏低（λ̇_el = -5 °/s，比弹道抛物线高 +13 °/s）-> 强抬头修正 */
        guide_reset(&gp);
        gp.los_inertial_valid = 1; gp.found = 1; gp.area_px2 = 20.0f;
        tp = guide_vision_start_us(1);
        for (int k = 0; k < 35; ++k) {
            float t_s = (float)(tp - guide_vision_start_us(1)) * 1e-6f;
            gp.dt_us = 20000u; gp.since_trigger_us = tp;
            gp.los_el_deg = -30.0f - 5.0f * (t_s - 0.68f);
            guide_step(&gp);
            tp += 20000u;
        }
        assert(gp.w_ref_pitch > 80.0f && gp.w10[0] > 800);

        /* 偏高（λ̇_el = -28 °/s，比弹道抛物线低 -10 °/s）-> 强低头修正 */
        guide_reset(&gp);
        gp.los_inertial_valid = 1; gp.found = 1; gp.area_px2 = 20.0f;
        tp = guide_vision_start_us(1);
        for (int k = 0; k < 35; ++k) {
            float t_s = (float)(tp - guide_vision_start_us(1)) * 1e-6f;
            gp.dt_us = 20000u; gp.since_trigger_us = tp;
            gp.los_el_deg = -30.0f - 28.0f * (t_s - 0.68f);
            guide_step(&gp);
            tp += 20000u;
        }
        assert(gp.w_ref_pitch < -120.0f && gp.w10[0] < -1200);
    }

    /* 3) F103 方案 A 偏航过载控制律定点精度、前馈门控、符号 [+u, -u, -u, +u] 与零滚转耦合 */
    /* 前馈开启：ay_cmd=+2.0 m/s², ay_filt=+1.0 m/s², r=0 -> u = 14*2 + 22*(2-1) = 28 + 22 = +50 µs */
    assert(f103_pn_yaw_us(2000, 1000, 0) == 50);
    assert(f103_pn_yaw_us(-2000, -1000, 0) == -50);
    /* 前馈关闭（<1.2 s）：u = 22*(2-1) = +22 µs */
    assert(f103_pn_yaw_us_gated(2000, 1000, 0, 0u) == 22);
    assert(f103_pn_yaw_us_gated(-2000, -1000, 0, 0u) == -22);
    /* 纯阻尼：ay_cmd=0, ay_filt=0, r=+100 °/s (1000) -> u = -0.921875*100 = -92 µs */
    assert(f103_pn_yaw_us(0, 0, 1000) == -92);
    assert(f103_pn_yaw_us(0, 0, -1000) == 92);
    int32_t pn_out[4] = {0, 0, 0, 0};
    for (int i = 0; i < 40; ++i)
        f103_guide_pn_alloc_step(0, 2000, 1000, 0, 15, pn_out);
    /* 右向过载指令对应 d1=R+Y, d2=R-Y, d3=R-Y, d4=R+Y */
    assert(pn_out[0] == 15 + 50 && pn_out[1] == 15 - 50 &&
           pn_out[2] == 15 - 50 && pn_out[3] == 15 + 50);
    assert(pn_out[0] + pn_out[2] == 30 && pn_out[1] + pn_out[3] == 30);
}

static void test_mix_bounds(void)
{
    /* 穷举小范围内的合法前态、两种斜率与反向/饱和目标。 */
    const int limit=5;
    for (int r=-limit; r<=limit; ++r)
    for (int a=-limit; a<=limit; ++a)
    for (int b=-limit; b<=limit; ++b) {
        if (f103_abs_us(r)+f103_pair_peak(a,b)>limit) continue;
        for (int target=-7; target<=7; ++target)
        for (int x=-8; x<=8; x+=4)
        for (int y=-8; y<=8; y+=4)
        for (int step=1; step<=5; step+=4) {
            int32_t out[4]={r+a,r+b,r-a,r-b}, prev[4];
            memcpy(prev,out,sizeof(prev));
            f103_mix_step(target,x,y,limit,step,out);
            for (int i=0; i<4; ++i) {
                assert(f103_abs_us(out[i])<=limit);
                assert(f103_abs_us(out[i]-prev[i])<=step);
            }
            assert(out[0]+out[2]==out[1]+out[3]);
            int32_t applied=(out[0]+out[2])/2;
            int32_t app_a=out[0]-applied, app_b=out[1]-applied;
            int32_t tx=x, ty=y, pk=f103_pair_peak(x,y);
            if (pk>limit) { tx=x*limit/pk; ty=y*limit/pk; }
            assert(f103_abs_us(tx-app_a)<=f103_abs_us(tx-a));
            assert(f103_abs_us(ty-app_b)<=f103_abs_us(ty-b));
            int32_t app_pk=f103_pair_peak(app_a,app_b);
            if (app_pk<=limit-f103_abs_us(r)) {
                int32_t r_tgt=f103_clamp_us(target, limit-f103_pair_peak(tx,ty));
                r_tgt=f103_clamp_us(r_tgt, limit-app_pk);
                assert(f103_abs_us(r_tgt-applied)<=f103_abs_us(r_tgt-r));
            }

            /* 同步穷举验证滚转优先混控器：满足总限幅、单路斜率、均值对称且滚转朝目标单调逼近。 */
            int32_t rp[4]={r+a,r+b,r-a,r-b};
            f103_mix_roll_priority_step(target,x,y,limit,step,rp);
            for (int i=0; i<4; ++i) {
                assert(f103_abs_us(rp[i])<=limit);
                assert(f103_abs_us(rp[i]-prev[i])<=step);
            }
            assert(rp[0]+rp[2]==rp[1]+rp[3]);
            int32_t rp_r=(rp[0]+rp[2])/2;
            int32_t r_clamped=f103_clamp_us(target, limit);
            assert(f103_abs_us(r_clamped-rp_r)<=f103_abs_us(r_clamped-r));
        }
    }
}

int main(void)
{
    /* 手动 START 也会进入 RECORDING。上一轮的 auto_fired 不能给新录像授权。 */
    for (unsigned fired = 0; fired <= 1; ++fired) {
        assert(!guide_session_enabled(0, fired, 1));
        assert(!guide_session_enabled(1, fired, 0));
    }
    assert(!guide_session_enabled(1, 0, 1));
    assert(guide_session_enabled(1, 1, 1));
    test_vision_los();
    test_guidance_kf_and_range();
    test_guidance_gain_and_limit();
    test_f103_control_math();
    test_roll_mix();
    test_pn_attitude_and_observer();
    test_mix_bounds();
    puts("PASS: rotated LOS, responsive guidance KF & range prime, F103 2000dps/zero-roll bq/roll LPF & D scaling");
    return 0;
}
