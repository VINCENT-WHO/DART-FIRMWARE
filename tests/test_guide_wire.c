/* 从 H750 的实际消息生成，经 COBS 和 CRC，到 F103 的每周期输出（含方案 A DART_GUIDE_PN 与原 DART_GUIDE）。 */
#include "guide_wire.h"
#include "flight_control.h"
#include <assert.h>
#include <stdio.h>

static f103_flight f;
static dart_imu imu;
static unsigned packets;
static uint8_t last_type;
static int deliver(uint8_t type, const void *data, unsigned n)
{
    uint8_t wire[DART_WIRE_MAX];
    size_t size = dart_encode(type, packets++, data, n, wire);
    dart_parser parser = {0};
    dart_packet packet;
    assert(size);
    for (size_t i=0; i<size; ++i)
        assert(dart_parse(&parser, wire[i], &packet) == (i+1 == size));
    last_type = type;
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
static int expected_roll_active(void)
{
    return F103_ROLL_STOP_US == 0u || (uint32_t)(imu.time_us - f.launch_us) < F103_ROLL_STOP_US;
}
static void assert_released(void)
{
    assert(!f.neutral_requested && !f.have_guide && !f.guiding && !f.guide_is_pn);
    assert(f.roll.lp_q && (expected_roll_active() ? f.roll.offset != 0 : f.roll.offset == 0));
    for (unsigned i=0; i<100 && f.roll_transition; ++i) {
        imu.time_us+=1000;
        f103_flight_step(&f,DART_LED_RECORDING,&imu);
    }
    assert(!f.roll_transition && (expected_roll_active() ? f.roll.offset != 0 : f.roll.offset == 0));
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
    /* 首帧检出：方案 A 过载 PN 初始 λ̇_hat=0 → ay_cmd=0，但仍激活俯仰/偏航阻尼 */
    frame(&g,1,25000);
    assert(f.guiding && !f.neutral_requested && f.w10[0]==0);
#if GUIDE_YAW_MODE == 1
    assert(last_type==DART_GUIDE_PN && f.guide_is_pn && f.yaw_ay_mmps2==0);
#else
    assert(last_type==DART_GUIDE && !f.guide_is_pn && f.w10[1]==0);
#endif
    for(unsigned i=0; i<20; ++i) {
        imu.time_us+=1000;
        f103_flight_step(&f,DART_LED_RECORDING,&imu);
    }
    /* 0.85 s：未到 F103_GUIDE_PITCH_START_US 时静默；到达后（与偏航同步 0.80 s）允许输出俯仰阻尼。 */
    if (imu.time_us < F103_GUIDE_PITCH_START_US) assert(f.offset[0]==f.offset[2]);

    /* 第 2 帧检出右向视线运动（0° → +0.5° / 25 ms = +20 °/s）：触发正右向过载指令 */
    g.los_inertial_valid=1;
    g.los_horiz_deg=0.5f;
    g.yaw_deg=5.0f;
    frame(&g,1,25000);
#if GUIDE_YAW_MODE == 1
    assert(last_type==DART_GUIDE_PN && f.guide_is_pn);
    assert(f.yaw_ay_mmps2>0 && f.yaw_ay_mmps2==g.ay_cmd_mmps2);
    int16_t init_ay=f.yaw_ay_mmps2;
    int16_t prev_ay=init_ay;
    /* 丢目标滑行：≤150 ms 短丢帧保持不衰减，150..300 ms 平滑衰减，且滚转持续工作 */
    for (unsigned i=0;i<12;++i) {
        frame(&g,0,25000);
        assert(f.guiding && f.guide_is_pn && (expected_roll_active() ? f.roll.offset != 0 : f.roll.offset == 0));
        if (i < 6) assert(f.yaw_ay_mmps2 == init_ay);
        assert(f.yaw_ay_mmps2>=0 && f.yaw_ay_mmps2<=prev_ay);
        prev_ay=f.yaw_ay_mmps2;
    }
    assert(prev_ay < init_ay && prev_ay < 2200); /* 300 ms 衰减后已显著低于初值 3500 mm/s² */
#elif GUIDE_YAW_MODE == 2
    assert(last_type==DART_GUIDE && !f.guide_is_pn);
    int16_t init_w=f.w10[1];
    assert(init_w<0 && init_w==g.w10[1]); /* 右向视线角速率 -> 左转负 w10[1] */
    int16_t prev_w=init_w;
    for (unsigned i=0;i<12;++i) {
        frame(&g,0,25000);
        assert(f.guiding && !f.guide_is_pn && (expected_roll_active() ? f.roll.offset != 0 : f.roll.offset == 0));
        if (i < 6) assert(f.w10[1] == init_w);
        assert(f.w10[1]<=0 && f.w10[1]>=prev_w);
        prev_w=f.w10[1];
    }
    assert(prev_w > init_w); /* >150 ms 后平滑衰减回零 */
#else
    int16_t last=f.w10[1];
    assert(last<0 && last==g.w10[1]);
    for (unsigned i=0;i<12;++i) {
        frame(&g,0,25000);
        assert(f.guiding && f.w10[1]==last && f.roll.offset);
    }
#endif
    uint8_t bad=0;
    deliver(DART_GUIDE_RELEASE,&bad,1);
    assert(f.have_guide);
    frame(&g,0,1);
    assert_released();
    frame(&g,0,25000);
    assert_released();
    uint32_t received=f.guide_us;
    imu.time_us+=1000;
    deliver(DART_GUIDE_NEUTRAL,&bad,1);
    deliver(DART_GUIDE,NULL,0);
    deliver(DART_GUIDE_PN,&bad,1);
    assert(f.guide_us==received);
    frame(&g,1,25000);
    assert(f.guiding && !f.neutral_requested);
    /* 验证原有 DART_GUIDE 速率包仍可在 F103 正常接收与切换 */
    uint8_t legacy[4] = {0x64, 0x00, 0x9C, 0xFF}; /* pitch=+100, yaw=-100 */
    deliver(DART_GUIDE, legacy, sizeof(legacy));
    assert(f.have_guide && !f.guide_is_pn && f.w10[0]==100 && f.w10[1]==-100);
    deliver(DART_GUIDE_NEUTRAL,NULL,0);
    deliver(DART_GUIDE_RELEASE,NULL,0);
    f103_flight_step(&f,DART_LED_RECORDING,&imu);
    assert(f.neutral_requested && !f.guiding);
    for (unsigned i=0; i<4; ++i) assert(!f.offset[i]);
    imu.time_us+=F103_GUIDE_TIMEOUT_US;
    f103_flight_step(&f,DART_LED_RECORDING,&imu);
    assert(!f.guiding && !f.have_guide);
    puts("PASS: PN Option A & legacy wire, hold/decay/release/reacquisition/forced neutral across both boards");
    return 0;
}
