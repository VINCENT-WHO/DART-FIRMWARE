#ifndef DART_GUIDE_LOG_H
#define DART_GUIDE_LOG_H
#include "protocol.h"

/* IMU.DLG 导引逐帧日志（类型 21），记录时间对齐惯性视线角、α-β 估计与方案 A 指令。 */
enum { DART_LOG_GUIDE = 21, DART_GUIDE_LOG_VERSION = 1 };
enum {
    GUIDE_LOG_FOUND     = 1u << 0,
    GUIDE_LOG_ACTIVE    = 1u << 1,
    GUIDE_LOG_RELEASE   = 1u << 2,
    GUIDE_LOG_PN_MODE   = 1u << 3,
    GUIDE_LOG_FROZEN    = 1u << 4,
    GUIDE_LOG_REJECTED  = 1u << 5,
    GUIDE_LOG_ATT_VALID = 1u << 6,
};

/* 32 字节小端定长记录，直接通过既有 log_packet() 写入 IMU.DLG。 */
typedef struct {
    uint32_t capture_us;       /* 帧完成相对触发时刻（µs） */
    int32_t  head_mdeg;        /* 曝光对齐时刻水平机头航向（0.001°，右正） */
    int32_t  lam_meas_mdeg;    /* 时间对齐水平惯性视线角观测（0.001°，右正） */
    int32_t  lam_hat_mdeg;     /* α-β 滤波后惯性视线角（0.001°，右正） */
    int32_t  lam_dot_mdeg_s;   /* α-β 估计视线角速率（0.001 °/s，右正） */
    int16_t  ay_cmd_mmps2;     /* 方案 A 偏航侧向过载指令（mm/s²，右正） */
    int16_t  pitch_w10;        /* 俯仰角速度指令（0.1 °/s，抬头正） */
    int16_t  yaw_w10;          /* 偏航角速度指令（0.1 °/s，左转正；PN 模式下为等价参考） */
    uint16_t dt_us_10;         /* 帧间步长（10 µs 单位，上限 655.35 ms） */
    uint8_t  ab_state;         /* 0=UNINIT 1=INIT1 2=RUNNING 3=FROZEN */
    uint8_t  flags;            /* GUIDE_LOG_* 位图 */
    uint8_t  version;          /* DART_GUIDE_LOG_VERSION */
    uint8_t  reserved;
} dart_guide_log;

_Static_assert(sizeof(dart_guide_log) == 32, "Guide log v1 layout must be 32 bytes");
_Static_assert(sizeof(dart_guide_log) + 4 <= DART_PAYLOAD_MAX, "Guide log must fit DLG");

#endif
