/* 正常固件的触发与 PWM 路径。主机模拟时钟，直接运行生产状态机。 */
#include "flight_control.h"
#include <assert.h>
#include <stdio.h>

static dart_imu sample(uint32_t us, int16_t ax)
{
    dart_imu s = {0};
    s.time_us = us;
    s.accel[0] = ax;
    s.flags = IMU_GYRO_VALID | IMU_ACCEL_VALID;
    return s;
}

static void test_trigger(void)
{
    f103_flight f = {0};
    dart_trigger fallback = {0};
    for (unsigned i = 0; i <= 20; ++i) {
        dart_imu s = sample(i*1000, i==20 ? 0 : 5000);
        f103_launch_step(&f, 1, &s);
        assert(!f.launched && (s.flags & IMU_TRIGGER_SOURCE));
        assert(!dart_record_trigger(&fallback, &s));
    }
    for (unsigned i = 0; i < 30; ++i) {
        dart_imu s = sample(30000+i*1000, 5000);
        f103_launch_step(&f, 0, &s);
        assert(!f.launched && !dart_record_trigger(&fallback, &s));
    }
    /* 超阈值的样本有断档。随后一段连续样本跨越微秒回绕。 */
    dart_imu s = sample(UINT32_MAX-20000u,5000);
    f103_launch_step(&f,1,&s);
    for (unsigned i=0; i<=21; ++i) {
        s = sample(UINT32_MAX-10000u+i*1000u,i==21 ? 0 : -5000);
        f103_launch_step(&f,1,&s);
        assert(f.launched == (i>=20));
        /* 模拟触发包丢失，下一包必须仍带触发位。 */
        if (i!=20) assert(dart_record_trigger(&fallback,&s) == (i==21));
    }
    assert(f.launch_us==9999u);
    /* 无 SOURCE 标志的调试固件由记录端自行触发。 */
    for (unsigned i=0; i<=20; ++i) {
        s=sample(i*1000,5000);
        assert(dart_record_trigger(&fallback,&s)==(i==20));
    }
}

static void check_neutral(const f103_flight *f)
{
    for (unsigned j=0; j<4; ++j) assert(f->offset[j]==0);
    assert(!f->guiding && !f->roll.offset && !f->roll.lp_q);
    assert(!f->yaw_damp.offset && !f->yaw_damp.lp_q);
}

static void test_bad_imu(void)
{
    f103_flight f = {0};
    for (unsigned i=0; i<=44; ++i) {
        dart_imu s = sample(i*1000, 5000);
        if (i==17 || i>=35) s.flags |= IMU_SPI_ERROR;
        f103_flight_step(&f, 2, &s);
        assert(!f.launched);
        check_neutral(&f);
    }
    const unsigned bad[] = {IMU_SPI_ERROR, IMU_ACCEL_VALID, IMU_GYRO_VALID,
                            IMU_SCHEDULE_LATE | IMU_ACCEL_VALID | IMU_GYRO_VALID};
    f.launched = 1;
    for (unsigned i=0; i<sizeof(bad)/sizeof(bad[0]); ++i) {
        for (unsigned guide=0; guide<=1; ++guide) {
            dart_imu s = sample(900000,0);
            s.gyro[0]=s.gyro[1]=1639;
            f.have_guide=0;
            if (guide) f103_receive_guide(&f,0,0,s.time_us);
            f103_flight_step(&f,3,&s);
            assert(f.offset[0]!=0 && f.guiding==guide);
            s.flags=bad[i];
            s.time_us+=1000;
            f103_flight_step(&f,3,&s);
            check_neutral(&f);
            assert(f.launched);
        }
    }
}

static void test_session_end(void)
{
    unsigned stop[] = {DART_LED_SAVING, DART_LED_DONE, DART_LED_ERROR,
                       DART_LED_USB, DART_LED_PREPARE, DART_LED_OFFLINE};
    for (unsigned i=0; i<sizeof(stop)/sizeof(stop[0]); ++i) {
        f103_flight f = {.launched=1};
        dart_imu s = sample(230000,0);
        s.gyro[0]=1639;
        f103_flight_step(&f,DART_LED_RECORDING,&s);
        s.time_us+=1000;
        f103_flight_step(&f,DART_LED_RECORDING,&s);
        assert(f.roll_est.angle_udeg && f.offset[0]);
        f103_receive_guide(&f, 1000,-200, s.time_us);
        f103_flight_step(&f,DART_LED_RECORDING,&s);
        assert(f.guiding && f.have_guide);
        f103_flight_step(&f,stop[i],&s);
        check_neutral(&f);
        assert(!f.roll_est.have_prev && !f.roll_est.angle_udeg && !f.roll_est.bias_raw);
        assert(!f.launched && !f.have_guide && !f.guide_us && !f.w10[0] && !f.w10[1]);
        assert(!(s.flags & IMU_TRIGGERED));
        /* 手动录像及延迟到达的旧包均不能重启。 */
        f103_receive_guide(&f, 1000, -200, s.time_us);
        f103_flight_step(&f,DART_LED_RECORDING,&s);
        check_neutral(&f);
        assert(!f.have_guide);
    }
    f103_flight f = {.launched=1};
    f103_recorder_change(&f,DART_LED_ARMED,DART_LED_ARMED);
    assert(f.launched);
    f103_recorder_change(&f,DART_LED_ARMED,DART_LED_RECORDING);
    assert(f.launched);
    f103_recorder_change(&f,DART_LED_RECORDING,DART_LED_DONE);
    f103_recorder_change(&f,DART_LED_DONE,DART_LED_ARMED);
    assert(!f.launched);
    for (unsigned i=0; i<=20; ++i) {
        dart_imu s=sample(i*1000,5000);
        f103_flight_step(&f,DART_LED_ARMED,&s);
        assert(f.launched==(i==20));
    }
    f103_recorder_change(&f,DART_LED_RECORDING,DART_LED_ARMED);
    assert(!f.launched);
}

static void check_slew(f103_flight *f, dart_imu *s)
{
    int32_t previous[4];
    memcpy(previous, f->offset, sizeof(previous));
    f103_flight_step(f,DART_LED_RECORDING,s);
    for (unsigned j=0;j<4;++j) {
        int32_t delta = f->offset[j]-previous[j];
        assert(delta>=-F103_GUIDE_SLEW_US && delta<=F103_GUIDE_SLEW_US);
    }
    s->time_us+=1000;
}

static void test_handover(void)
{
    f103_flight f={.launched=1};
    dart_imu s=sample(0,0);
    s.gyro[0]=600;
    for(unsigned i=0; i<800; ++i) {
        if (i==790) s.gyro[0]=0;
        f103_flight_step(&f,DART_LED_RECORDING,&s);
        s.time_us+=1000;
    }
    assert(f.offset[1]>150 && !f.guiding);
    f103_receive_guide(&f,-525,-373,s.time_us);
    for(unsigned i=0; i<F103_GUIDE_TIMEOUT_US/1000; ++i) {
        check_slew(&f,&s);
        assert(f.guiding);
    }
    assert(f.offset[1]<f.roll.offset && f.offset[3]>f.roll.offset);
    assert(f.offset[0]+f.offset[2]==2*f.roll.offset);
    assert(f.offset[1]+f.offset[3]==2*f.roll.offset);
    check_slew(&f,&s);
    assert(!f.guiding && f.roll_transition);
    /* 超时过渡中重新接管，同样必须从上一次写入的偏置继续。 */
    f103_receive_guide(&f,525,373,s.time_us);
    check_slew(&f,&s);
    assert(f.guiding);
    s.time_us+=F103_GUIDE_TIMEOUT_US;
    for(unsigned i=0; i<200 && f.roll_transition; ++i) check_slew(&f,&s);
    assert(!f.roll_transition && !f.guiding);
    for (unsigned i=0;i<4;++i) assert(f.offset[i]==f.roll.offset);
    /* 退出会话需要直接回中。 */
    f103_flight_step(&f,DART_LED_DONE,&s);
    check_neutral(&f);
}
static void test_pitch_gyro_damping(void)
{
    /* 1) 发射后 < F103_GUIDE_PITCH_START_US（0.75 s）：俯仰门控未投入，即便有 100 °/s 低头也不输出俯仰差模。 */
    f103_flight f_early = {.launched = 1, .launch_us = 0};
    dart_imu s_early = sample(750000u, 0);
    s_early.gyro[1] = 1638; /* ~+100 °/s 低头 */
    f103_receive_guide(&f_early, 0, 0, s_early.time_us);
    f103_flight_step(&f_early, DART_LED_RECORDING, &s_early);
    assert(f_early.guiding);
    for (unsigned i = 0; i < 4; ++i) assert(f_early.offset[i] == 0);

    /* 2) 发射后 >= 1.30 s（1.35 s）：右手系 gyro[1] 低头为正，指令 w10[0] 抬头为正，内环负反馈阻尼。 */
    f103_flight f = {.launched = 1, .launch_us = 0};
    dart_imu s = sample(1350000u, 0);
    s.gyro[1] = 1638; /* ~+100 °/s（机头向下低头） */
    f103_receive_guide(&f, 0, 0, s.time_us);
    f103_flight_step(&f, DART_LED_RECORDING, &s);
    assert(f.guiding);
#if F103_GUIDE_PITCH_ENABLE
    /* 低头时应输出抬头偏置 [+, +, -, -] 抑制低头。 */
    assert(f.offset[0] > 0 && f.offset[1] > 0 && f.offset[2] < 0 && f.offset[3] < 0);
#else
    for (unsigned i = 0; i < 4; ++i) assert(f.offset[i] == 0);
#endif

    /* 已以 100 °/s 低头且指令也要求 -100 °/s 低头时，误差接近零，不应继续放大输出。 */
    f103_flight f2 = {.launched = 1, .launch_us = 0};
    f103_receive_guide(&f2, -1000, 0, s.time_us);
    f103_flight_step(&f2, DART_LED_RECORDING, &s);
    assert(f2.guiding);
    for (unsigned i = 0; i < 4; ++i) assert(f2.offset[i] == 0);
}

static void test_continuous_roll(void)
{
    /* 同一组 IMU 数据分别走纯滚转和三轴混控。导引、释放、重获和
     * 断流均不能改变滚转估计或打断其反馈。 */
    const dart_packet release = {.type=DART_GUIDE_RELEASE};
    for (int sign=-1; sign<=1; sign+=2) {
        f103_flight pure={0}, mixed={0};
        for (unsigned t=0; t<=1400; ++t) {
            dart_imu s=sample(t*1000, t<=20 ? 5000 : 0);
            unsigned led=t<=20 ? DART_LED_ARMED : DART_LED_RECORDING;
            if (t>=850 && t<1200) s.gyro[0]=sign*512;
            if ((t>=820 && t<1000) || (t>=1100 && t<=1200)) {
                if (t%20==0) f103_receive_guide(&mixed, 500, -300, s.time_us);
            } else if (t==1000) {
                f103_guide_packet(&mixed,&release,s.time_us);
            }
            dart_imu ref=s;
            f103_flight_step(&pure,led,&ref);
            f103_flight_step(&mixed,led,&s);
            assert(mixed.roll_est.angle_udeg==pure.roll_est.angle_udeg);
            assert(mixed.roll.offset==pure.roll.offset);
            assert(mixed.guiding==((t>=820 && t<1000) || (t>=1100 && t<1300)));
            if (t==980 || t==1170) {
                assert(sign*pure.roll.offset>0);
                assert(mixed.offset[0]!=mixed.offset[2] && mixed.offset[1]!=mixed.offset[3]);
            }
            if (t==1299) {
#if F103_ROLL_STOP_US > 0u
                assert(pure.roll.offset==0 && mixed.roll.offset==0);
#else
                assert(sign*pure.roll.offset>0);
#endif
                assert(mixed.offset[0]!=mixed.offset[2] && mixed.offset[1]!=mixed.offset[3]);
            }
            if (t==1099 || t==1400) assert(!mixed.roll_transition);
            assert(mixed.offset[0]+mixed.offset[2]==mixed.offset[1]+mixed.offset[3]);
            if (t>=900 && (t<1000 || (t>=1020 && t<1100) || (t>=1135 && t<1200) || t>=1250)) {
                assert(mixed.offset[0]+mixed.offset[2]==2*pure.roll.offset);
                assert(mixed.offset[1]+mixed.offset[3]==2*pure.roll.offset);
            }
        }
    }
    /* 验证 1.20 s 后滚转持续启用且偏航优先：大偏航需求占满后滚转仅使用剩余余量，不挤压偏航。 */
    {
        f103_flight f = {.launched=1, .launch_us=0};
        for (unsigned t=1200; t<=1450; ++t) {
            dart_imu s = sample(t*1000u, 0);
            s.gyro[0] = (int16_t)(100 * 32768 / 2000); /* 持续滚转扰动，要求较大滚转舵量 */
            /* 偏航误差 150 °/s -> YawR ≈ +236 µs，留给滚转余量 ≈ 64 µs */
            f103_receive_guide(&f, 0, -1500, s.time_us);
            f103_flight_step(&f, DART_LED_RECORDING, &s);
        }
        int32_t r_applied = (f.offset[0] + f.offset[2]) / 2;
        int32_t yaw_applied = ((f.offset[0] + f.offset[3]) - (f.offset[1] + f.offset[2])) / 4;
        assert(f.roll.offset > 60);             /* 滚转控制器 1.20 s 后仍在工作 */
        assert(yaw_applied >= 230 && yaw_applied <= 242); /* 偏航完整拿到全额舵量，未被滚转挤压 */
        assert(r_applied > 0 && r_applied == f103_servo_limit(F103_GUIDE_MAX_US) - yaw_applied);
    }
    /* 验证 1.30 s 后俯仰+偏航组合超限分配：保持 P:Y 比例不变等比缩放到恰好满限幅（375 µs = 25°），
     * 超限时滚转余量为 0；未超限时保留全部 P+Y，剩余余量分配给滚转。 */
    {
        f103_flight f = {.launched=1, .launch_us=0};
        for (unsigned t=1300; t<=1550; ++t) {
            dart_imu s = sample(t*1000u, 0);
            s.gyro[0] = (int16_t)(100 * 32768 / 2000);
            /* 1.30 s 后同时给大俯仰（+150 °/s -> P_raw ≈ +198 µs）与大偏航（-200 °/s -> Y_raw ≈ +315 µs），
             * 合计 513 µs > 375 µs，必须按 P:Y 比例等比缩放到恰好 375 µs（P'≈145, Y'≈230），滚转让至 0。 */
            f103_receive_guide(&f, 1500, -2000, s.time_us);
            f103_flight_step(&f, DART_LED_RECORDING, &s);
        }
        int32_t lim = f103_servo_limit(F103_GUIDE_MAX_US);
        int32_t r_applied = (f.offset[0] + f.offset[2]) / 2;
        int32_t p_x4 = (f.offset[0] + f.offset[1]) - (f.offset[2] + f.offset[3]);
        int32_t y_x4 = (f.offset[0] + f.offset[3]) - (f.offset[1] + f.offset[2]);
        int32_t p_applied = p_x4 / 4;
        int32_t y_applied = y_x4 / 4;
        assert(lim == 375);
        assert(r_applied == 0);
        assert(p_x4 + y_x4 == 4 * lim);
        /* 保持 P:Y 原始比例 198:315 ≈ 0.629（允许定点取整 ±2 µs） */
        assert(p_applied >= 143 && p_applied <= 147);
        assert(y_applied >= 228 && y_applied <= 232);
        assert(f.offset[0] == lim && f.offset[2] == -lim);

        /* 未超限时：P_raw≈+79 µs (60 °/s) + Y_raw≈+126 µs (80 °/s) = 205 µs < 375 µs，剩余 170 µs 全分给滚转。 */
        f103_flight f2 = {.launched=1, .launch_us=0};
        for (unsigned t=1300; t<=1550; ++t) {
            dart_imu s = sample(t*1000u, 0);
            s.gyro[0] = (int16_t)(100 * 32768 / 2000);
            f103_receive_guide(&f2, 600, -800, s.time_us);
            f103_flight_step(&f2, DART_LED_RECORDING, &s);
        }
        int32_t r2 = (f2.offset[0] + f2.offset[2]) / 2;
        int32_t p2_x4 = (f2.offset[0] + f2.offset[1]) - (f2.offset[2] + f2.offset[3]);
        int32_t y2_x4 = (f2.offset[0] + f2.offset[3]) - (f2.offset[1] + f2.offset[2]);
        int32_t p2 = p2_x4 / 4;
        int32_t y2 = y2_x4 / 4;
        assert(p2 >= 77 && p2 <= 81 && y2 >= 124 && y2 <= 128);
        assert(r2 > 0 && p2_x4 + y2_x4 + 4 * r2 == 4 * lim);
        assert(f2.offset[0] == lim);
    }
}

static void test_pn_accel_inner_loop(void)
{
    /* 1) 就绪静止窗 Y 轴加速度零偏估计 + ±68 LSB (±0.05g) 安全限幅 */
    f103_flight f = {0};
    for (unsigned i = 0; i < 128; ++i) {
        dart_imu s = sample(i * 1000u, 0);
        s.accel[1] = 20;   /* +0.015 g 静止偏移 */
        s.accel[2] = 1365; /* +1.0 g */
        f103_flight_step(&f, DART_LED_ARMED, &s);
    }
    assert(f.ay_est.bias_valid && f.ay_est.bias_raw == 20);

    /* 大倾角发射架场景（如 10° 滚转，acc_y ≈ 240 LSB）必须被安全限幅在 ±68 LSB */
    f103_flight f_tilt = {0};
    for (unsigned i = 0; i < 128; ++i) {
        dart_imu s = sample(i * 1000u, 0);
        s.accel[1] = 240;
        s.accel[2] = 1344;
        f103_flight_step(&f_tilt, DART_LED_ARMED, &s);
    }
    assert(f_tilt.ay_est.bias_valid && f_tilt.ay_est.bias_raw == F103_PN_AY_BIAS_MAX_LSB);

    /* 2) 发射后 1 kHz 一阶低通（fc ≈ 14.5 Hz, a = 1/12）与方案 A 过载闭环输出 */
    f.launched = 1;
    f.launch_us = 130000u;
    /* 施加向右气动加速度 ay_R = +1.0 m/s² -> acc_y - bias ≈ -139 LSB -> acc_y = 20 - 139 = -119 */
    for (unsigned ms = 0; ms < 120; ++ms) {
        dart_imu s = sample(130000u + ms * 1000u, 0);
        s.accel[1] = -119;
        f103_flight_step(&f, DART_LED_RECORDING, &s);
    }
    /* 120 ms ≈ 11*tau，低通应完全收敛至 +998 mm/s²（约 +1.0 m/s²） */
    assert(f.ay_est.filt_mmps2 >= 990 && f.ay_est.filt_mmps2 <= 1010);

    /* 下发方案 A 指令：pitch=0, ay_cmd=+2.0 m/s² (2000 mm/s²)，当前 r=+10 °/s (gyro[2]=-164) */
    /* 1) 发射后 < 1.20 s：前馈未启用，仅反馈 + 阻尼：u = 22*(2.0 - 1.0) - 0.9219*10.0 = +13 µs */
    uint32_t t_now = 250000u;
    f103_receive_guide_pn(&f, 0, 2000, t_now);
    assert(f.guide_is_pn && f.have_guide && f.yaw_ay_mmps2 == 2000);
    for (unsigned ms = 0; ms < 40; ++ms) {
        dart_imu s = sample(t_now + ms * 1000u, 0);
        s.accel[1] = -119;
        s.gyro[2] = -164; /* r ≈ +10.0 °/s */
        f103_flight_step(&f, DART_LED_RECORDING, &s);
    }
    assert(f.guiding);
    assert(f.offset[0] >= 11 && f.offset[0] <= 15);
    assert(f.offset[0] == f.offset[3] && f.offset[1] == f.offset[2] && f.offset[0] == -f.offset[1]);

    /* 2) 发射后 ≥ 1.20 s：前馈自动投入，u = 14*2.0 + 22*(2.0 - 1.0) - 0.9219*10.0 = +41 µs */
    uint32_t t_ff = f.launch_us + F103_PN_FF_START_US;
    f103_receive_guide_pn(&f, 0, 2000, t_ff);
    for (unsigned ms = 0; ms < 40; ++ms) {
        dart_imu s = sample(t_ff + ms * 1000u, 0);
        s.accel[1] = -119;
        s.gyro[2] = -164;
        f103_flight_step(&f, DART_LED_RECORDING, &s);
    }
    assert(f.guiding);
    assert(f.offset[0] >= 39 && f.offset[0] <= 43);
    assert(f.offset[0] == f.offset[3] && f.offset[1] == f.offset[2] && f.offset[0] == -f.offset[1]);

    /* 断流超时必须清除 guide_is_pn 与 yaw_ay_mmps2 并平滑退回滚转 */
    dart_imu s_to = sample(t_ff + 40000u + F103_GUIDE_TIMEOUT_US, 0);
    f103_flight_step(&f, DART_LED_RECORDING, &s_to);
    assert(!f.guiding && !f.have_guide && !f.guide_is_pn && f.yaw_ay_mmps2 == 0);
}

static void test_early_yaw_damping(void)
{
#if F103_YAW_DAMP_ENABLE
    /* 0) 就绪静止窗 Z 轴陀螺零偏校准与发射锁存。 */
    {
        f103_flight f = {0};
        for (unsigned i = 0; i < 128u; ++i) {
            dart_imu s = sample(i * 1000u, 0);
            s.accel[2] = 1365;
            s.gyro[2] = -5; /* ~-0.305 °/s 静止零偏 */
            f103_flight_step(&f, DART_LED_ARMED, &s);
        }
        assert(f.yaw_est.bias_valid && f.yaw_est.bias_raw == -5);
        /* 发射后静止（gyro[2]==bias_raw）时相对偏航角与偏航输出必须保持 0。 */
        f.launched = 1;
        f.launch_us = 128000u;
        for (unsigned ms = 0; ms < 250u; ++ms) {
            dart_imu s = sample(128000u + ms * 1000u, 0);
            s.gyro[2] = -5;
            f103_flight_step(&f, DART_LED_RECORDING, &s);
        }
        assert(f.yaw_est.angle_udeg == 0 && f.yaw_damp.offset == 0);
    }

    /* 1) 0~0.8 s 前段：角度 + 速率 + 角加速度 + 积分零位保持。
     *    偏离零位（即使之后角速度降为 0）仍持续输出拉回 0° 的恢复力矩，且 120 ms 后积分递增。 */
    for (int sign = -1; sign <= 1; sign += 2) {
        f103_flight f = {.launched = 1, .launch_us = 0};
        /* 前 50 ms 给 ±40 °/s 偏转约 ±2°，之后角速度回零，保持常值角度偏差。 */
        for (unsigned ms = 0; ms < 300; ++ms) {
            dart_imu s = sample(ms * 1000u, 0);
            if (ms < 50) s.gyro[2] = (int16_t)(sign * 40 * 32768 / 2000);
            check_slew(&f, &s);
            assert(!f.guiding);
            assert(f.offset[0] + f.offset[2] == 0 && f.offset[1] + f.offset[3] == 0);
        }
        /* 此时 gyro[2]=0，但相对偏航角约 ±2° 且已过 120 ms，比例+积分必须持续拉回 0°。 */
        int32_t yaw_r = ((f.offset[0] + f.offset[3]) - (f.offset[1] + f.offset[2])) / 4;
        assert(sign * f.yaw_est.angle_udeg > 1800000);
        assert(sign * f.yaw_damp.int_us >= 10);
        assert(sign * yaw_r >= 34 && sign * yaw_r <= F103_YAW_DAMP_LIMIT_US);
        assert(f.offset[0] == yaw_r && f.offset[1] == -yaw_r &&
               f.offset[2] == -yaw_r && f.offset[3] == yaw_r);
    }

    /* 2) 出膛超大偏航角速率（200 °/s）受独立限幅 ±F103_YAW_DAMP_LIMIT_US 保护。 */
    {
        f103_flight f = {.launched = 1, .launch_us = 0};
        for (unsigned ms = 0; ms < 120; ++ms) {
            dart_imu s = sample(ms * 1000u, 0);
            s.gyro[2] = (int16_t)(200 * 32768 / 2000);
            check_slew(&f, &s);
        }
        int32_t yaw_r = ((f.offset[0] + f.offset[3]) - (f.offset[1] + f.offset[2])) / 4;
        assert(yaw_r == F103_YAW_DAMP_LIMIT_US);
    }

    /* 3) 滚转优先 + 偏航积分抗饱和回退：滚转占用大部分行程时滚转全额优先、偏航让位且积分不疯涨。 */
    {
        f103_flight f = {.launched = 1, .launch_us = 0};
        for (unsigned ms = 0; ms < 400; ++ms) {
            dart_imu s = sample(ms * 1000u, 0);
            if (ms < 52) s.gyro[0] = (int16_t)(1000 * 32768 / 2000);
            s.gyro[2] = (int16_t)(200 * 32768 / 2000);
            f103_flight_step(&f, DART_LED_RECORDING, &s);
        }
        int32_t roll_lim = f103_servo_limit(F103_ROLL_LIMIT_US);
        int32_t r_applied = (f.offset[0] + f.offset[2]) / 2;
        int32_t yaw_applied = ((f.offset[0] + f.offset[3]) - (f.offset[1] + f.offset[2])) / 4;
        assert(f.roll.offset > 220 && f.roll.offset < roll_lim);
        assert(r_applied == f.roll.offset);
        int32_t room = roll_lim - f103_abs_us(f.roll.offset);
        assert(room < F103_YAW_DAMP_LIMIT_US);
        assert(yaw_applied == room);
        for (unsigned i = 0; i < 4; ++i) assert(f103_abs_us(f.offset[i]) <= roll_lim);

        int32_t int_before_sat = f.yaw_damp.int_mdeg_ms;
        /* 滚转满饱和时偏航完全让位至 0，且偏航积分必须冻结回退不继续同向增长。 */
        for (unsigned ms = 400; ms < 450; ++ms) {
            dart_imu s = sample(ms * 1000u, 0);
            s.gyro[0] = (int16_t)(1000 * 32768 / 2000);
            s.gyro[2] = (int16_t)(200 * 32768 / 2000);
            f103_flight_step(&f, DART_LED_RECORDING, &s);
        }
        assert(f.roll.offset == roll_lim);
        assert(f.yaw_damp.int_mdeg_ms <= int_before_sat);
        for (unsigned i = 0; i < 4; ++i) assert(f.offset[i] == roll_lim);
    }

    /* 4) 导引接管后释放安全门控（had_guide）：
     *    一旦进入过导引且航向已转向 +30°，丢目标释放后必须退回纯速率阻尼（不拉回发射 0°）。 */
    {
        f103_flight f = {.launched = 1, .launch_us = 0};
        dart_imu s = sample(700000u, 0);
        s.gyro[2] = (int16_t)(80 * 32768 / 2000); /* +80 °/s 左转 */
        for (unsigned ms = 0; ms < 100; ++ms) check_slew(&f, &s);
        assert(!f.guiding && !f.had_guide && f.offset[0] > 60 && f.offset[1] < -60);

        /* 0.8 s 切入导引，模拟转向并积累大航向角（~+20°） */
        f103_receive_guide(&f, 0, 1500, s.time_us);
        for (unsigned ms = 0; ms < 160; ++ms) {
            if (ms % 20 == 0) f103_receive_guide(&f, 0, 1500, s.time_us);
            check_slew(&f, &s);
            assert(f.guiding && f.had_guide);
        }
        assert(f.offset[0] < 0 && f.offset[1] > 0);
        assert(f.yaw_est.angle_udeg > 15000000); /* 已积累 > 15° 航向角 */

        /* 丢目标释放且当前角速度归零：必须退回纯速率阻尼（输出平滑归 0，绝不因 15° 航向角打满右舵拉回）。 */
        const dart_packet rel = {.type = DART_GUIDE_RELEASE};
        f103_guide_packet(&f, &rel, s.time_us);
        s.gyro[2] = 0;
        for (unsigned ms = 0; ms < 150; ++ms) check_slew(&f, &s);
        assert(!f.guiding && !f.roll_transition);
        assert(f.yaw_damp.int_mdeg_ms == 0 && f.yaw_damp.int_us == 0);
        for (unsigned i = 0; i < 4; ++i) assert(f.offset[i] == 0);

        /* 释放后若有新角速度扰动（+80 °/s），仍保留纯速率阻尼抑制摆尾。 */
        s.gyro[2] = (int16_t)(80 * 32768 / 2000);
        for (unsigned ms = 0; ms < 100; ++ms) check_slew(&f, &s);
        int32_t yaw_r = ((f.offset[0] + f.offset[3]) - (f.offset[1] + f.offset[2])) / 4;
        int32_t expected_damp = (int32_t)((800LL * F103_YAW_DAMP_KD_Q8 + 1280) / 2560);
        if (expected_damp > F103_YAW_DAMP_LIMIT_US) expected_damp = F103_YAW_DAMP_LIMIT_US;
        assert(yaw_r >= expected_damp - 2 && yaw_r <= expected_damp + 2);
    }

    /* 5) 闭环物理仿真验证（基于 REC00060-075 实飞辨识模型：G17=4.2/2.5/8.0, lag=40/50 ms）：
     *    在 REC00071(+125 °/s²) 与 REC00075(-150 °/s²) 两端常值偏置及离架冲击下，
     *    0.80 s 制导前航向角均收敛至 ±2° 内、角速度收敛至 ±5 °/s 内，高舵效大滞后无振荡。 */
    {
        struct {
            double r0, d_trim, G17;
            unsigned lag_ms;
            double max_abs_psi, max_abs_r;
        } cases[] = {
            { -40.0,  125.0, 4.2, 40u, 1.5, 4.0 }, /* REC00071 型 */
            { -55.0, -150.0, 4.2, 40u, 1.5, 4.0 }, /* REC00075 型 */
            { -55.0, -150.0, 2.5, 40u, 2.0, 7.0 }, /* 低舵效包线 */
            { -90.0, -180.0, 8.0, 50u, 1.5, 5.0 }, /* 高舵效大滞后包线 */
        };
        for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c) {
            f103_flight f = {.launched = 1, .launch_us = 0};
            double u_buf[900] = {0};
            double psi = 0.0; /* 触发定零（右偏正，°） */
            double r = cases[c].r0;
            double vy = 0.0;
            for (unsigned ms = 0; ms < 750u; ++ms) {
                double V = 21.0 - 7.0 * (ms / 750.0);
                double q = (V / 17.0) * (V / 17.0);
                double G = cases[c].G17 * q;
                double wn = 6.0 * (V / 17.0);
                double gamma = (vy / V) * (180.0 / 3.14159265358979323846);
                double beta = psi - gamma;

                dart_imu s = sample((50u + ms) * 1000u, 0);
                /* 机体 gyro[2] 为左转正 = -r */
                double gz = -r;
                int32_t raw_z = (int32_t)(gz * 32768.0 / 2000.0 + (gz >= 0 ? 0.5 : -0.5));
                if (raw_z > 32767) raw_z = 32767;
                if (raw_z < -32768) raw_z = -32768;
                s.gyro[2] = (int16_t)raw_z;
                f103_flight_step(&f, DART_LED_RECORDING, &s);

                int32_t yaw_r = ((f.offset[0] + f.offset[3]) - (f.offset[1] + f.offset[2])) / 4;
                u_buf[ms + cases[c].lag_ms] = (double)yaw_r;

                double rdot = -(wn * wn) * beta - 2.0 * 0.28 * wn * r + G * u_buf[ms] + cases[c].d_trim;
                double ay = 0.20 * q * beta;
                r += rdot * 0.001;
                psi += r * 0.001;
                vy += ay * 0.001;
            }
            assert(psi >= -cases[c].max_abs_psi && psi <= cases[c].max_abs_psi);
            assert(r >= -cases[c].max_abs_r && r <= cases[c].max_abs_r);
        }
    }
#endif
}

int main(void)
{
    test_early_yaw_damping();
    test_pn_accel_inner_loop();
    test_continuous_roll();
    test_pitch_gyro_damping();
    test_handover();
    test_session_end();
    test_bad_imu();
    test_trigger();
    puts("PASS: launch, IMU validity, session end, roll/guide handover and timeout");
    return 0;
}
