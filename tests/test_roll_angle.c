/* 直接运行 F103 采样控制路径。闭环部分是单轴模型，不代表实测舵效。 */
#include "flight_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static dart_imu tick(f103_flight *f, uint32_t us, int16_t gx, int16_t ax, unsigned led)
{
    dart_imu s = {.time_us=us, .gyro={gx,0,0}, .accel={ax,0,1365},
                  .flags=IMU_ACCEL_VALID | IMU_GYRO_VALID};
    f103_flight_step(f, led, &s);
    return s;
}

static void test_initial_reference(int sign)
{
    f103_flight f = {0};
    const int bias = sign * 16;
    uint32_t us = UINT32_MAX - 160000u;
    /* 先静止，再走完整的 20 ms 触发。采样时钟在前段回绕。 */
    for (unsigned i=0; i<128; ++i, us+=1000)
        tick(&f, us, bias, 0, DART_LED_ARMED);
    assert(f.roll_est.bias_raw == bias);
    for (unsigned i=0; i<=20; ++i, us+=1000) {
        dart_imu s = tick(&f, us, bias, 5000, DART_LED_ARMED);
        assert(f.launched == (i==20) && !f.roll_est.angle_udeg);
        assert(s.gyro[0] == bias && !f.offset[0]);
    }
    /* 250 °/s × 32 ms = 8°，随后角速度为零。P=8*4=32 µs，积分自 120 ms 起投入 70 ms -> +6 µs，共 38 µs。 */
    for (unsigned i=0; i<190; ++i, us+=1000)
        tick(&f, us, bias + (i<32 ? sign*4096 : 0), 0, DART_LED_RECORDING);
    assert(f.roll_est.angle_udeg == sign*8000000 && !f.roll.lp);
    for (unsigned i=0; i<4; ++i) assert(f.offset[i] == sign*38);

    /* 单帧错误立即回中，不能抹掉之前的 8°，也不能跨故障补积分。 */
    dart_imu bad = {.time_us=us, .flags=IMU_SPI_ERROR, .gyro={32767,0,0}};
    f103_flight_step(&f, DART_LED_RECORDING, &bad);
    assert(!f.offset[0] && !f.roll_est.have_prev);
    tick(&f, us+1000, bias+4096, 0, DART_LED_RECORDING);
    assert(f.roll_est.angle_udeg == sign*8000000);
    tick(&f, us+10000, bias, 0, DART_LED_RECORDING);
    assert(f.roll_est.angle_udeg == sign*8000000);
    f103_recorder_change(&f, DART_LED_RECORDING, DART_LED_DONE);
    assert(!f.roll_est.angle_udeg && !f.roll_est.bias_raw && !f.roll_est.have_prev);
}

static void test_saturation_and_wrap(void)
{
    f103_flight f = {.launched=1};
    tick(&f, 0, 16384, 0, DART_LED_RECORDING);
    tick(&f, 1500, 16384, 0, DART_LED_RECORDING);
    assert(f.roll_est.angle_udeg == 1500000); /* 1000 °/s，实际间隔 1.5 ms */
    for (unsigned t=2; t<=200; ++t) {
        tick(&f, t*1000, 16384, 0, DART_LED_RECORDING);
        if (t==120) assert(f.offset[0]==F103_ROLL_LIMIT_US && f.roll_est.angle_udeg==120000000);
    }
    assert(f.roll_est.angle_udeg == -160000000);
    for (unsigned t=201; t<=400; ++t)
        tick(&f, t*1000, 0, 0, DART_LED_RECORDING);
    assert(f.offset[0] == -F103_ROLL_LIMIT_US);
}

static void test_guide_reference(void)
{
    f103_flight f = {.launched=1};
    tick(&f, 0, 0, 0, DART_LED_RECORDING);
    f103_receive_guide(&f, 0, 0, 1000);
    for (unsigned t=1; t<=200; ++t) {
        if (t==81) {
            dart_packet p = {.type=DART_GUIDE_NEUTRAL};
            f103_guide_packet(&f, &p, t*1000);
        }
        tick(&f, t*1000, t<=96 ? 2048 : 0, 0, DART_LED_RECORDING);
        if (t<81) {
            assert(f.guiding && f.offset[0]>0);
            for (unsigned i=1; i<4; ++i) assert(f.offset[i]==f.offset[0]);
        } else if (t<181) assert(!f.offset[0]); /* 强制回中仍优先于滚转 */
        if (t==181) assert(f.offset[0] == F103_GUIDE_SLEW_US);
    }
    assert(!f.guiding && !f.roll_transition);
    assert(f.roll_est.angle_udeg == 12000000 && f.offset[0] >= 48 && f.offset[0] <= 60);
}

/* 每 20 ms 锁存一次 PWM，叠加纯延迟。四片各 0.392 mN·m/°，15 µs/°，
 * Ixx=1.844e-4 kg·m²。比较的是模型真实角与真实角速度，避免只验证估计量。 */
static void test_closed_loop(double gain, unsigned settle_ms, unsigned with_guide)
{
    double worst_angle=0, worst_rate=0;
    for (int sign=-1; sign<=1; sign+=2)
    for (unsigned delay=25; delay<=45; delay+=10)
    for (unsigned phase=0; phase<20; ++phase) {
        f103_flight f = {.launched=1};
        double angle=0, rate=0;
        int command[64] = {0}, held=0;
        /* 导引期间用四路共模驱动滚转模型，检验切入后的滚转响应。 */
        for (unsigned t=0; t<settle_ms; ++t) {
            if (t==75) rate=sign*156.0; /* 合成瞬时滚转扰动 */
            if (with_guide && t>=200 && t%25==0) f103_receive_guide(&f, 450, -225, t*1000);
            tick(&f, t*1000, (int16_t)lround(rate*32768/2000), 0, DART_LED_RECORDING);
            assert(f.guiding==(with_guide && t>=200));
            command[t%64] = (f.offset[0]+f.offset[1]+f.offset[2]+f.offset[3])/4;
            if (t>=delay && (t-delay)%20==phase) held=command[(t-delay)%64];
            double acc = -gain*held;
            angle += (rate + 0.0005*acc)*0.001;
            rate += 0.001*acc;
            if (t>=699 && t<800) {
                worst_angle = fmax(worst_angle, fabs(angle));
                worst_rate = fmax(worst_rate, fabs(rate));
            }
            if (t+101>=settle_ms) assert(fabs(angle)<0.5 && fabs(rate)<5);
        }
    }
    printf("Roll model G=%.3f, guide=%u, 700-800 ms: max |angle| %.3f deg, max |rate| %.3f deg/s\n",
           gain, with_guide, worst_angle, worst_rate);
}

int main(void)
{
    test_initial_reference(1);
    test_initial_reference(-1);
    test_saturation_and_wrap();
    test_guide_reference();
    /* 验证实测常值偏置 R_trim=+32 us（G=24.4, lag=35/40 ms）下，0.70-0.80 s 稳态滚转收敛到 2° 以内。 */
    for (unsigned delay=35; delay<=40; delay+=5) {
        f103_flight f = {.launched=1};
        double angle=0, rate=0, max78=0;
        int command[64] = {0}, held=0;
        for (unsigned t=0; t<1000; ++t) {
            double dl = (t>=40 && t<90) ? -1000.0 : 0.0;
            tick(&f, t*1000u, (int16_t)lround(rate*32768/2000), 0, DART_LED_RECORDING);
            command[t%64] = (f.offset[0]+f.offset[1]+f.offset[2]+f.offset[3])/4;
            if (t>=delay && (t-delay)%20==0) held=command[(t-delay)%64];
            double acc = -24.4*(held - 32.0) + dl;
            angle += (rate + 0.0005*acc)*0.001;
            rate += 0.001*acc;
            if (t>=700 && t<=800) max78 = fmax(max78, fabs(angle));
        }
        assert(max78 < 2.0 && fabs(angle) < 1.0);
    }
    const double nominal = 4 * 0.392e-3 / (15 * 1.844e-4) * (180 / 3.141592653589793);
    for (unsigned guide=0; guide<=1; ++guide) {
        test_closed_loop(nominal, 1200, guide);
        /* 低舵效敏感性。历史 YAML 的四片 8° 示例与单片力矩推算不一致，分开验证。 */
        test_closed_loop(0.75*nominal, 1600, guide);
#if F103_ROLL_STOP_US == 0u || F103_ROLL_STOP_US >= 3000000u
#if F103_ROLL_KI_Q4 == 0
        test_closed_loop(1190.0/(8*15), 3000, guide);
#endif
#endif
    }
#if F103_ROLL_STOP_US > 0u
    /* 验证滚转控制在 F103_ROLL_STOP_US 之后严格归零（不再挤压偏航舵量）。 */
    {
        f103_flight f = {.launched=1};
        tick(&f, F103_ROLL_STOP_US - 1000u, (int16_t)lround(100.0*32768/2000), 0, DART_LED_RECORDING);
        assert(f.roll.offset != 0);
        tick(&f, F103_ROLL_STOP_US, (int16_t)lround(100.0*32768/2000), 0, DART_LED_RECORDING);
        assert(f.roll.offset == 0);
        for (unsigned i=0; i<4; ++i) assert(f.offset[i] == 0);
    }
#endif
    puts("PASS: relative roll PD, zero bias, gaps, saturation, handover and model response");
    return 0;
}
