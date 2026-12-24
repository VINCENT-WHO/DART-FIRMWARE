#ifndef DART_ROLL_LOG_H
#define DART_ROLL_LOG_H
#include "protocol.h"

/* 单独的可选记录，原始 IMU 的包长、内容和时钟均不变。 */
enum { DART_LOG_ROLL=20, DART_ROLL_LOG_VERSION=1, DART_PWM_PERIOD_US=20000 };
enum { ROLL_MODE_OFF, ROLL_MODE_ACTIVE, ROLL_MODE_GUIDE, ROLL_MODE_CENTER,
       ROLL_MODE_INVALID, ROLL_MODE_HANDOVER };
enum { ROLL_LOG_UNCERTAIN=1, ROLL_LOG_BIAS_VALID=2, ROLL_LOG_CLIPPED=4 };

/* 小端。除 pwm_start_us 外，动态字段均来自写入该帧预装寄存器的同一 IMU 样本。 */
typedef struct {
    uint32_t sequence, sample_us, pwm_start_us, launch_us;
    int32_t angle_udeg;
    int16_t rate_dps10, acc_dps2_10, bias_raw, roll_us;
    uint16_t pwm_us[4], neutral_us[4];
    uint16_t angle_kp_q8, rate_kp_q4, rate_kd_q8, limit_us, acc_limit;
    int8_t sign;
    uint8_t mode;
    uint16_t imu_flags;
    uint8_t version, status;
} dart_roll_log;
_Static_assert(sizeof(dart_roll_log)==60, "Roll log v1 layout");
_Static_assert(sizeof(dart_roll_log)+4<=DART_PAYLOAD_MAX, "Roll log must fit DLG");

static inline int dart_roll_log_packet(const dart_packet *p)
{
    return p->type==DART_ROLL_LOG && p->length==sizeof(dart_roll_log) &&
           p->data[offsetof(dart_roll_log, version)]==DART_ROLL_LOG_VERSION;
}
#endif
