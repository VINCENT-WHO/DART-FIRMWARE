#ifndef DART_AUTO_RECORD_H
#define DART_AUTO_RECORD_H

#include "protocol.h"

/* BMI088 仍使用已经验证的 ±24g 量程；阈值以毫 g 表示，便于修改。 */
#define DART_AUTO_THRESHOLD_MG 3000u
/* 触发只看单轴：0=X（机体长轴）1=Y 2=Z；合量仅用于 CSV 记录。 */
#define DART_AUTO_TRIGGER_AXIS 0
/* INFO.TXT 里显示的阈值文本，必须与上面的宏保持一致。 */
#define DART_AUTO_THRESHOLD_TEXT "3.000g(X)"
#define DART_AUTO_HOLD_US 20000u
#define DART_AUTO_DURATION_US 10000000u
#define DART_AUTO_PRE_SAMPLES 200u
#define DART_AUTO_MAX_SAMPLE_GAP_US 2500u

typedef struct {
    uint32_t first_above_us;
    uint32_t last_sample_us;
    unsigned above;
    unsigned have_last;
} dart_trigger;

/* 只看 X 轴加速度绝对值（DART_AUTO_TRIGGER_AXIS）。无效样本/采样间断会清除计时。 */
int dart_trigger_update(dart_trigger *state, const dart_imu *sample);
/* 正常 F103 用本地 1 kHz 样本统一判定，触发位持续到会话结束。
 * 旧版与调试固件不带 SOURCE 位，由 H750 按原判据记录。 */
static inline int dart_record_trigger(dart_trigger *fallback, const dart_imu *sample)
{
    if (!(sample->flags & IMU_TRIGGER_SOURCE)) return dart_trigger_update(fallback, sample);
    return (sample->flags & IMU_TRIGGERED) && (sample->flags & IMU_ACCEL_VALID) &&
           !(sample->flags & (IMU_SPI_ERROR | IMU_SCHEDULE_LATE));
}

uint32_t dart_accel_norm_mg(const int16_t accel[3]);

/* 输出 Excel 可读的十进制数据；相对时间可以为负，表示触发前的缓存。 */
int dart_imu_csv_line(char *out, size_t capacity, const dart_imu *sample,
                      uint32_t trigger_f1_us);
extern const char dart_imu_csv_header[];

#endif
