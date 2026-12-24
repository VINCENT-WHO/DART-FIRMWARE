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
int main(void)
{
    test_trigger();
    puts("PASS: F103 launch and H750 recording agree, dropout/wrap/debug fallback");
    return 0;
}
