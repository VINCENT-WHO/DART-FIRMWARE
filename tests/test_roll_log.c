/* 通过 TIM2 相位模拟、双板协议和 DLG 编码，生成由主机解码器交叉验证的日志。 */
#include "roll_recorder.h"
#include <assert.h>
#include <stdio.h>

static void save(FILE *file, unsigned type, uint32_t rx_us, const void *data, unsigned len)
{
    static uint32_t seq;
    uint8_t bytes[DART_WIRE_MAX], payload[DART_PAYLOAD_MAX];
    assert(len+4 <= sizeof(payload));
    dart_put32(payload, rx_us);
    memcpy(payload+4, data, len);
    size_t n = dart_encode(type, seq++, payload, len+4, bytes);
    assert(n && fwrite(bytes, 1, n, file)==n);
}

static void send_snapshot(FILE *file, const dart_roll_log *log, uint32_t rx_us)
{
    uint8_t frame[DART_WIRE_MAX];
    dart_parser parser={0};
    dart_packet p;
    size_t n = dart_encode(DART_ROLL_LOG, log->sequence, log, sizeof(*log), frame);
    assert(n);
    for (size_t i=0; i<n; ++i)
        assert(dart_parse(&parser, frame[i], &p)==(i+1==n));
    assert(dart_roll_log_packet(&p));
    save(file, DART_LOG_ROLL, rx_us, p.data, p.length);
    p.length--;
    assert(!dart_roll_log_packet(&p));
}

int main(int argc, char **argv)
{
    assert(argc==2);
    FILE *file=fopen(argv[1],"wb");
    assert(file);
    const uint32_t start=UINT32_MAX-10500u;
    f103_roll_recorder rec={0};
    f103_flight flight={.launched=1, .launch_us=start};
    flight.roll_est.bias_raw=-8;
    flight.roll_est.bias_valid=1;
    dart_roll_log out;
    unsigned count=0;
    uint16_t pwm[4];
    for (unsigned t=0; t<=100; ++t) {
        dart_imu s={.sequence=t, .time_us=start+t*1000, .flags=IMU_GYRO_VALID|IMU_ACCEL_VALID};
        s.gyro[0]=-8-2048; /* 去偏后 -125 °/s */
        if (t==40) f103_receive_guide(&flight, 300, -100, s.time_us);
        f103_flight_step(&flight, DART_LED_RECORDING, &s);
        save(file, 16, 5000+t*1000, &s, sizeof(s));
        for (unsigned i=0; i<4; ++i) pwm[i]=f103_neutral_us[i]+flight.offset[i];
        uint16_t phase=(t*1000+250)%DART_PWM_PERIOD_US;
        if (f103_roll_record(&rec,&flight,&s,pwm,s.time_us+50,phase,phase+2,&out)) {
            ++count;
            assert(t==count*20 && out.sequence==t-1);
            assert(out.pwm_start_us==s.time_us-200 && out.sample_us==s.time_us-1000);
            assert(out.angle_udeg==-(int32_t)(t-1)*125000);
            assert(out.mode==(t<=40 ? ROLL_MODE_ACTIVE : ROLL_MODE_GUIDE));
            assert(out.status==ROLL_LOG_BIAS_VALID);
            send_snapshot(file,&out,6200+t*1000);
        }
    }
    assert(count==5);
    const char end[]="FINAL failed=0 csv_rows=101";
    save(file, 19, 110000, end, sizeof(end)-1);
    assert(fclose(file)==0);

    /* 写入横跨装载边沿，或采样断开整个周期。不得将不确定值当作有效指令。 */
    dart_imu s={.flags=IMU_GYRO_VALID|IMU_ACCEL_VALID};
    assert(f103_roll_record(&rec,&flight,&s,pwm,start+119798,19998,1,&out));
    assert(out.status & ROLL_LOG_UNCERTAIN);
    assert(f103_roll_record(&rec,&flight,&s,pwm,start+149000,9200,9202,&out));
    assert(out.status & ROLL_LOG_UNCERTAIN);
    f103_flight_reset(&flight);
    assert(!f103_roll_record(&rec,&flight,&s,pwm,0,0,1,&out) && !rec.primed);
    puts("PASS: PWM preload, tick wrap, mode, uncertain frames and roll DLG wire format");
    return 0;
}
