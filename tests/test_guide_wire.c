/* 从 H750 的实际消息生成，经 COBS 和 CRC，到 F103 的每周期输出。 */
#include "guide_wire.h"
#include "flight_control.h"
#include <assert.h>
#include <stdio.h>

static f103_flight f;
static dart_imu imu;
static unsigned packets;
static int deliver(uint8_t type, const void *data, unsigned n)
{
    uint8_t wire[DART_WIRE_MAX];
    size_t size = dart_encode(type, packets++, data, n, wire);
    dart_parser parser = {0};
    dart_packet packet;
    assert(size);
    for (size_t i=0; i<size; ++i)
        assert(dart_parse(&parser, wire[i], &packet) == (i+1 == size));
    f103_guide_packet(&f, &packet, imu.time_us);
    return 0;
}
static void frame(guide_state *g, int found, uint32_t dt)
{
    g->found=found;
    g->dt_us=dt;
    g->since_trigger_us+=dt;
    imu.time_us+=dt;
    if (guide_step(g)) assert(!guide_send(g, deliver));
    f103_flight_step(&f, DART_LED_RECORDING, &imu);
}
static void assert_released(void)
{
    assert(!f.neutral_requested && !f.have_guide && !f.guiding);
    assert(f.roll.lp_q && f.roll.offset);
    for (unsigned i=0; i<100 && f.roll_transition; ++i) {
        imu.time_us+=1000;
        f103_flight_step(&f,DART_LED_RECORDING,&imu);
    }
    assert(!f.roll_transition && f.roll.offset);
    for (unsigned i=0; i<4; ++i) assert(f.offset[i]==f.roll.offset);
}
int main(void)
{
    guide_state g;
    guide_reset(&g);
    f.launched=1;
    imu.flags=IMU_GYRO_VALID | IMU_ACCEL_VALID;
    imu.gyro[0]=imu.gyro[1]=1639; /* 两条反馈路径均有非零输入 */
    g.pitch_deg=GUIDE_CAM_TILT_DEG;
    frame(&g,0,GUIDE_START_US-25000);
    assert(!packets);
    frame(&g,0,25000);
    assert_released();
    frame(&g,1,25000);
    assert(f.guiding && !f.neutral_requested && f.w10[0]==0 && f.w10[1]==0);
    for(unsigned i=0; i<20; ++i) {
        imu.time_us+=1000;
        f103_flight_step(&f,DART_LED_RECORDING,&imu);
    }
    assert(f.offset[0]>f.offset[2]); /* 正常零速包仍做俯仰阻尼 */
    g.yaw_deg=5.0f;
    frame(&g,1,25000);
    int16_t last=f.w10[1];
    assert(last<0 && last==g.w10[1]);
    for (unsigned i=0;i<12;++i) {
        frame(&g,0,25000);
        assert(f.guiding && f.w10[1]==last && f.roll.offset);
    }
    uint8_t bad=0;
    deliver(DART_GUIDE_RELEASE,&bad,1);
    assert(f.have_guide && f.w10[1]==last);
    frame(&g,0,1);
    assert_released();
    frame(&g,0,25000);
    assert_released();
    uint32_t received=f.guide_us;
    imu.time_us+=1000;
    deliver(DART_GUIDE_NEUTRAL,&bad,1);
    deliver(DART_GUIDE,NULL,0);
    assert(f.guide_us==received);
    frame(&g,1,25000);
    assert(f.guiding && !f.neutral_requested);
    deliver(DART_GUIDE_NEUTRAL,NULL,0);
    deliver(DART_GUIDE_RELEASE,NULL,0);
    f103_flight_step(&f,DART_LED_RECORDING,&imu);
    assert(f.neutral_requested && !f.guiding);
    for (unsigned i=0; i<4; ++i) assert(!f.offset[i]);
    imu.time_us+=F103_GUIDE_TIMEOUT_US;
    f103_flight_step(&f,DART_LED_RECORDING,&imu);
    assert(!f.guiding && !f.have_guide);
    puts("PASS: unobserved/zero-rate/hold/release/reacquisition/forced neutral across both boards");
    return 0;
}
