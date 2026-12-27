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
    s.gyro[0]=1450;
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
    /* 右手系 gyro[1] 低头为正；指令 w10[0] 抬头为正，内环必须做负反馈阻尼。 */
    f103_flight f = {.launched = 1};
    dart_imu s = sample(900000, 0);
    s.gyro[1] = 1638; /* ~+100 °/s（机头向下低头） */
    f103_receive_guide(&f, 0, 0, s.time_us);
    f103_flight_step(&f, DART_LED_RECORDING, &s);
    assert(f.guiding);
#if F103_GUIDE_PITCH_ENABLE
    /* 低头时应输出抬头偏置 [+, +, -, -] 抑制低头。 */
    assert(f.offset[0] > 0 && f.offset[1] > 0 && f.offset[2] < 0 && f.offset[3] < 0);
#else
    /* 俯仰暂关时，零偏航指令下俯仰不输出任何差模（跟踪与阻尼均屏蔽）。 */
    for (unsigned i = 0; i < 4; ++i) assert(f.offset[i] == 0);
#endif

    /* 已以 100 °/s 低头且指令也要求 -100 °/s 低头时，误差接近零，不应继续放大输出。 */
    f103_flight f2 = {.launched = 1};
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
            if (t>=900 && (t<1200 || t>=1250)) {
                assert(mixed.offset[0]+mixed.offset[2]==2*pure.roll.offset);
                assert(mixed.offset[1]+mixed.offset[3]==2*pure.roll.offset);
            }
        }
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

int main(void)
{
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
