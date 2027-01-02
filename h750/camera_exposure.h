#ifndef DART_CAMERA_EXPOSURE_H
#define DART_CAMERA_EXPOSURE_H
#include <stdint.h>

/* 固定24MHz XCLK；PLL寄存器3034=1A,3035=11,3036=78,3037=13,3108=01。
 * sysclk=24MHz*120/3/1/2*2/5/2=96MHz，HTS=1892，行周期19.708333us。
 * 采用整数行曝光（与Linux OV5640驱动一致），1600us四舍五入为81行。
 * 3500..3502保存lines<<4，低4位保持0。参考：
 * https://github.com/torvalds/linux/blob/master/drivers/media/i2c/ov5640.c
 * ov5640_get_sysclk / ov5640_set_exposure / ov5640_set_autoexposure。 */
#define DART_CAMERA_XCLK_HZ 24000000u
#define DART_CAMERA_SYSCLK_HZ 96000000u
#define DART_CAMERA_HTS 1892u
#define DART_CAMERA_EXPOSURE_US 1600u
/* 350A[1:0]:350B为10位增益，单位1/16倍；0x010 = 1x，0x020 = 2x，0x040 = 4x。 */
#define DART_CAMERA_GAIN_RAW 32u
#define DART_CAMERA_EXPOSURE_LINES ((uint32_t)(((uint64_t)DART_CAMERA_EXPOSURE_US * \
    DART_CAMERA_SYSCLK_HZ + (uint64_t)DART_CAMERA_HTS * 500000u) / \
    ((uint64_t)DART_CAMERA_HTS * 1000000u)))
#define DART_CAMERA_EXPOSURE_RAW (DART_CAMERA_EXPOSURE_LINES << 4)
#define DART_CAMERA_EXPOSURE_NS ((uint32_t)((uint64_t)DART_CAMERA_EXPOSURE_LINES * \
    DART_CAMERA_HTS * 1000000000u / DART_CAMERA_SYSCLK_HZ))

/* 曝光和增益均手动（3503 bit0=1、bit1=1）；保留其他控制位。 */
static inline int camera_apply_fixed_exposure(int (*read_reg)(unsigned),
                                              int (*write_reg)(unsigned, unsigned))
{
    int mode = read_reg(0x3503);
    if (mode < 0) return -1;
    if (write_reg(0x3503, (unsigned)mode | 3u)) return -1;
    if (write_reg(0x3500, (DART_CAMERA_EXPOSURE_RAW >> 16) & 0x0fu) ||
        write_reg(0x3501, (DART_CAMERA_EXPOSURE_RAW >> 8) & 0xffu) ||
        write_reg(0x3502, DART_CAMERA_EXPOSURE_RAW & 0xffu)) return -1;
    if (write_reg(0x350a, (DART_CAMERA_GAIN_RAW >> 8) & 3u) ||
        write_reg(0x350b, DART_CAMERA_GAIN_RAW & 0xffu)) return -1;
    return 0;
}

/* 在相机启动/稳定后回读，失败则不允许进入采集。 */
static inline int camera_verify_fixed_exposure(int (*read_reg)(unsigned))
{
    static const unsigned regs[] = {0x3034,0x3035,0x3036,0x3037,0x3108,
        0x380c,0x380d,0x3500,0x3501,0x3502,0x350a,0x350b};
    static const unsigned expected[] = {0x1a,0x11,0x78,0x13,0x01,
        DART_CAMERA_HTS >> 8,DART_CAMERA_HTS & 255,
        DART_CAMERA_EXPOSURE_RAW >> 16,(DART_CAMERA_EXPOSURE_RAW >> 8) & 255,
        DART_CAMERA_EXPOSURE_RAW & 255,
        (DART_CAMERA_GAIN_RAW >> 8) & 3u,DART_CAMERA_GAIN_RAW & 255};
    for (unsigned i = 0; i < sizeof(regs)/sizeof(regs[0]); ++i)
        if (read_reg(regs[i]) != (int)expected[i]) return -1;
    int mode = read_reg(0x3503);
    return mode >= 0 && (mode & 3) == 3 ? 0 : -1;
}

/* ─────────────────────────── OV7725 固定曝光与增益 ───────────────────────────
 * 固定 24MHz XCLK；COM4(0x0D)=0x41（4x PLL → 96MHz VCO），
 * CLKRC(0x11)=0x02（分频 (2+1)*2=6 → PCLK=16MHz）。
 * QVGA YUV422（DM_LN=0, EXHC=0）：每行 576 像素 × 2 字节 = 1152 PCLK = 72.000us，
 * 每帧 278 行（240 有效 + 38 VBLANK）→ 帧周期 20.016ms（49.96 fps，与 OV5640 一致）。
 * 曝光寄存器：AECH(0x08)=lines>>8，AEC(0x10)=lines&0xFF；1600us 四舍五入为 22 行（1584us）。
 * 增益寄存器：GAIN(0x00)，Gain = 2^popcount(GAIN[7:4]) * (1 + GAIN[3:0]/16)，
 * 共用 DART_CAMERA_GAIN_RAW（1/16x 单位，32u = 2.0x → GAIN=0x10）。 */
#define DART_OV7725_COM4_VAL     0x41u
#define DART_OV7725_CLKRC_VAL    0x02u
#define DART_OV7725_PCLK_HZ      16000000u
#define DART_OV7725_LINE_PCLKS   1152u
#define DART_OV7725_VTS_LINES    278u

#define DART_OV7725_EXPOSURE_LINES_RAW ((uint32_t)(((uint64_t)DART_CAMERA_EXPOSURE_US * \
    DART_OV7725_PCLK_HZ + (uint64_t)DART_OV7725_LINE_PCLKS * 500000u) / \
    ((uint64_t)DART_OV7725_LINE_PCLKS * 1000000u)))
#define DART_OV7725_EXPOSURE_LINES \
    (DART_OV7725_EXPOSURE_LINES_RAW < 1u ? 1u : \
    (DART_OV7725_EXPOSURE_LINES_RAW > DART_OV7725_VTS_LINES ? DART_OV7725_VTS_LINES : \
     DART_OV7725_EXPOSURE_LINES_RAW))
#define DART_OV7725_EXPOSURE_NS ((uint32_t)((uint64_t)DART_OV7725_EXPOSURE_LINES * \
    DART_OV7725_LINE_PCLKS * 1000000000u / DART_OV7725_PCLK_HZ))

/* 把通用 1/16x 增益（如 16=1x, 32=2x, 64=4x）编码为 OV7725 GAIN(0x00) 寄存器值。 */
static inline uint8_t camera_ov7725_gain_reg(uint32_t gain_q4)
{
    if (gain_q4 <= 16u) return 0x00u;
    unsigned shift = 0u;
    while (shift < 4u && gain_q4 >= (32u << shift)) shift++;
    uint32_t half = shift ? (1u << (shift - 1u)) : 0u;
    uint32_t scaled = (gain_q4 + half) >> shift;
    uint32_t frac = scaled > 16u ? scaled - 16u : 0u;
    if (frac > 15u) {
        if (shift < 4u) { shift++; frac = 0u; }
        else frac = 15u;
    }
    return (uint8_t)((((1u << shift) - 1u) << 4) | (frac & 0x0fu));
}

/* 把 OV7725 GAIN(0x00) 寄存器值还原为实际 1/16x 增益（便于日志与验证）。 */
static inline uint32_t camera_ov7725_gain_q4(uint8_t gain_reg)
{
    uint32_t mult = 1u;
    for (unsigned bit = 4u; bit < 8u; ++bit)
        if (gain_reg & (1u << bit)) mult <<= 1;
    return mult * (16u + (uint32_t)(gain_reg & 0x0fu));
}

/* 关闭 OV7725 AGC(COM8 bit2) 与 AEC(COM8 bit0)，保留其余位（含 AWB），写入固定快门与增益。 */
static inline int camera_ov7725_apply_fixed_exposure(int (*read_reg)(unsigned),
                                                     int (*write_reg)(unsigned, unsigned))
{
    int mode = read_reg(0x13u);
    if (mode < 0) return -1;
    if (write_reg(0x13u, (unsigned)mode & ~0x05u)) return -1;
    if (write_reg(0x08u, (DART_OV7725_EXPOSURE_LINES >> 8) & 0xffu) ||
        write_reg(0x10u, DART_OV7725_EXPOSURE_LINES & 0xffu)) return -1;
    if (write_reg(0x00u, camera_ov7725_gain_reg(DART_CAMERA_GAIN_RAW))) return -1;
    return 0;
}

/* OV7725 稳定后回读时钟、快门、增益与手动位，任何偏差均拒绝进入采集。 */
static inline int camera_ov7725_verify_fixed_exposure(int (*read_reg)(unsigned))
{
    const unsigned regs[] = {0x0du, 0x11u, 0x08u, 0x10u, 0x00u};
    const unsigned expected[] = {
        DART_OV7725_COM4_VAL,
        DART_OV7725_CLKRC_VAL,
        (DART_OV7725_EXPOSURE_LINES >> 8) & 0xffu,
        DART_OV7725_EXPOSURE_LINES & 0xffu,
        camera_ov7725_gain_reg(DART_CAMERA_GAIN_RAW),
    };
    for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); ++i)
        if (read_reg(regs[i]) != (int)expected[i]) return -1;
    int mode = read_reg(0x13u);
    return mode >= 0 && (mode & 0x05) == 0 ? 0 : -1;
}
#endif
