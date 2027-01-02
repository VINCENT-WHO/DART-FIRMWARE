#ifndef DART_CAMERA_DETECT_H
#define DART_CAMERA_DETECT_H
#include <stdint.h>

/* 支持的相机模组型号（上电/准备录像时按 SCCB 自动识别）。 */
typedef enum {
    CAM_SENSOR_NONE   = 0,
    CAM_SENSOR_OV5640 = 1,
    CAM_SENSOR_OV7725 = 2,
} camera_sensor_t;

/* 8 位 SCCB 写地址（读地址为 addr | 1）。 */
#define DART_CAM_ADDR_OV5640 0x78u
#define DART_CAM_ADDR_OV7725 0x42u

/* 芯片识别寄存器与期望值。 */
#define DART_OV5640_REG_ID_HI  0x300Au
#define DART_OV5640_REG_ID_LO  0x300Bu
#define DART_OV5640_ID_HI      0x56u
#define DART_OV5640_ID_LO      0x40u
#define DART_OV5640_REG_RWTEST 0x503Du
#define DART_OV5640_RWTEST_XOR 0x80u

#define DART_OV7725_REG_PID    0x0Au
#define DART_OV7725_REG_VER    0x0Bu
#define DART_OV7725_REG_MIDH   0x1Cu
#define DART_OV7725_REG_MIDL   0x1Du
#define DART_OV7725_PID        0x77u
#define DART_OV7725_VER        0x21u
#define DART_OV7725_MIDH       0x7Fu
#define DART_OV7725_MIDL       0xA2u
/* EXHCL(0x2B) 为全 8 位可读写寄存器，且不受 AEC/AGC/AWB 覆写。 */
#define DART_OV7725_REG_RWTEST 0x2Bu
#define DART_OV7725_RWTEST_XOR 0x55u

/* OV7725 COM3[7:6] 硬件翻转位（0x80=VFLIP, 0x40=HFLIP），默认 0 由固件统一旋转。 */
#ifndef DART_OV7725_COM3_FLIP
#define DART_OV7725_COM3_FLIP 0x00u
#endif

static inline const char *camera_sensor_name(camera_sensor_t sensor)
{
    switch (sensor) {
    case CAM_SENSOR_OV5640: return "OV5640";
    case CAM_SENSOR_OV7725: return "OV7725";
    default:                return "NONE";
    }
}

typedef struct {
    camera_sensor_t sensor;
    unsigned id_matches;
    unsigned id_attempts;
    int id_hi;
    int id_lo;
    int mid_hi;
    int mid_lo;
    int rw_ok;
    int rw_old;
    int rw_test;
    int rw_back;
} camera_probe_result_t;

typedef struct {
    int (*read16)(uint8_t addr, uint16_t reg);
    int (*write16)(uint8_t addr, uint16_t reg, uint8_t val);
    int (*read8)(uint8_t addr, uint8_t reg);
    int (*write8)(uint8_t addr, uint8_t reg, uint8_t val);
    void (*delay_ms)(uint32_t ms);
    void (*reset_errors)(void);
} camera_probe_ops_t;

/* 纯逻辑双模组 SCCB 自动探测：
 *   1) 先测 OV5640（0x78，16 位寄存器 0x300A/0x300B == 0x56/0x40），
 *      首次命中后连续校验 attempts 次；
 *   2) 未命中 OV5640 则清空总线错误并测 OV7725（0x42，8 位寄存器 0x0A/0x0B == 0x77/0x21），
 *      连续校验 attempts 次并读出制造商 ID（0x1C/0x1D）；
 *   3) 可选执行可逆读写测试（check_rw != 0）。 */
static inline camera_sensor_t camera_probe_detect(const camera_probe_ops_t *ops,
                                                  unsigned attempts,
                                                  unsigned check_rw,
                                                  camera_probe_result_t *out)
{
    camera_probe_result_t res;
    res.sensor = CAM_SENSOR_NONE;
    res.id_matches = 0;
    res.id_attempts = attempts;
    res.id_hi = res.id_lo = res.mid_hi = res.mid_lo = -1;
    res.rw_ok = 0;
    res.rw_old = res.rw_test = res.rw_back = -1;

    if (!ops || !attempts) {
        if (out) *out = res;
        return CAM_SENSOR_NONE;
    }

    /* 1. 探测 OV5640 */
    if (ops->read16) {
        int hi = ops->read16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_ID_HI);
        int lo = ops->read16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_ID_LO);
        res.id_hi = hi;
        res.id_lo = lo;
        if (hi == (int)DART_OV5640_ID_HI && lo == (int)DART_OV5640_ID_LO) {
            unsigned good = 1u;
            for (unsigned i = 1u; i < attempts; ++i) {
                if (ops->delay_ms) ops->delay_ms(5u);
                hi = ops->read16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_ID_HI);
                lo = ops->read16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_ID_LO);
                if (hi == (int)DART_OV5640_ID_HI && lo == (int)DART_OV5640_ID_LO) good++;
            }
            res.id_matches = good;
            if (good == attempts) {
                if (check_rw && ops->write16) {
                    int old = ops->read16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_RWTEST);
                    res.rw_old = old;
                    if (old >= 0 &&
                        ops->write16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_RWTEST,
                                     (uint8_t)(old ^ DART_OV5640_RWTEST_XOR)) == 0) {
                        res.rw_test = ops->read16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_RWTEST);
                        (void)ops->write16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_RWTEST, (uint8_t)old);
                        res.rw_back = ops->read16(DART_CAM_ADDR_OV5640, DART_OV5640_REG_RWTEST);
                        res.rw_ok = (res.rw_test == (old ^ (int)DART_OV5640_RWTEST_XOR) &&
                                     res.rw_back == old);
                    }
                }
                if (!check_rw || res.rw_ok) res.sensor = CAM_SENSOR_OV5640;
            }
            if (out) *out = res;
            return res.sensor;
        }
    }

    /* 2. 未发现 OV5640，清理前次地址探测 NACK 计数后探测 OV7725 */
    if (ops->reset_errors) ops->reset_errors();
    if (ops->delay_ms) ops->delay_ms(2u);

    if (ops->read8) {
        int pid = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_PID);
        int ver = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_VER);
        res.id_hi = pid;
        res.id_lo = ver;
        if (pid == (int)DART_OV7725_PID && ver == (int)DART_OV7725_VER) {
            unsigned good = 1u;
            for (unsigned i = 1u; i < attempts; ++i) {
                if (ops->delay_ms) ops->delay_ms(5u);
                pid = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_PID);
                ver = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_VER);
                if (pid == (int)DART_OV7725_PID && ver == (int)DART_OV7725_VER) good++;
            }
            res.id_matches = good;
            res.mid_hi = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_MIDH);
            res.mid_lo = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_MIDL);
            if (good == attempts) {
                if (check_rw && ops->write8) {
                    int old = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_RWTEST);
                    res.rw_old = old;
                    if (old >= 0 &&
                        ops->write8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_RWTEST,
                                    (uint8_t)(old ^ DART_OV7725_RWTEST_XOR)) == 0) {
                        res.rw_test = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_RWTEST);
                        (void)ops->write8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_RWTEST, (uint8_t)old);
                        res.rw_back = ops->read8(DART_CAM_ADDR_OV7725, DART_OV7725_REG_RWTEST);
                        res.rw_ok = (res.rw_test == (old ^ (int)DART_OV7725_RWTEST_XOR) &&
                                     res.rw_back == old);
                    }
                }
                if (!check_rw || res.rw_ok) res.sensor = CAM_SENSOR_OV7725;
            }
        }
    }

    if (out) *out = res;
    return res.sensor;
}

#endif
