/* 验证 OV5640 / OV7725 曝光与固定 2x 增益寄存器配置、回读校验及双模组自动探测逻辑。 */
#include "camera_exposure.h"
#include "camera_detect.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned regs[65536], writes, fail_read, fail_write;
static int read_reg(unsigned reg) { return reg == fail_read ? -1 : (int)regs[reg]; }
static int write_reg(unsigned reg, unsigned value)
{
    if (reg == fail_write) return -1;
    assert(value <= 255); regs[reg] = value; writes++; return 0;
}

static void reset_ov5640(void)
{
    memset(regs, 0, sizeof(regs)); writes = 0; fail_read = fail_write = 0xffff;
    regs[0x3034] = 0x1a; regs[0x3035] = 0x11; regs[0x3036] = 0x78;
    regs[0x3037] = 0x13; regs[0x3108] = 1;
    regs[0x380c] = DART_CAMERA_HTS >> 8; regs[0x380d] = DART_CAMERA_HTS & 255;
}

static void test_ov5640_exposure(void)
{
    assert(DART_CAMERA_EXPOSURE_US == 1600);
    assert(DART_CAMERA_EXPOSURE_LINES == 81);
    assert(DART_CAMERA_EXPOSURE_RAW == 0x510);
    assert(DART_CAMERA_EXPOSURE_NS == 1596375);
    assert(DART_CAMERA_GAIN_RAW == 0x20);
    for (unsigned mode = 0; mode < 256; ++mode) {
        reset_ov5640(); regs[0x3503] = mode;
        regs[0x350a] = 3; regs[0x350b] = 0xff; /* 先前自动增益不能残留。 */
        assert(camera_apply_fixed_exposure(read_reg, write_reg) == 0);
        assert(regs[0x3503] == (mode | 3u) && writes == 6);
        assert(regs[0x3500] == 0 && regs[0x3501] == 0x05 && regs[0x3502] == 0x10);
        assert(regs[0x350a] == 0 && regs[0x350b] == 0x20);
        assert(camera_verify_fixed_exposure(read_reg) == 0);
        regs[0x3503] &= ~2u; /* 自动增益意外重启必须被回读检查发现。 */
        assert(camera_verify_fixed_exposure(read_reg) == -1);
    }
    const unsigned verify_regs[] = {0x3034,0x3035,0x3036,0x3037,0x3108,0x380c,0x380d,0x3500,0x3501,0x3502,0x3503,0x350a,0x350b};
    for (unsigned i = 0; i < sizeof(verify_regs)/sizeof(verify_regs[0]); ++i) {
        reset_ov5640(); assert(camera_apply_fixed_exposure(read_reg, write_reg) == 0);
        fail_read = verify_regs[i]; assert(camera_verify_fixed_exposure(read_reg) == -1);
        fail_read = 0xffff; regs[verify_regs[i]] ^= 1;
        assert(camera_verify_fixed_exposure(read_reg) == -1);
    }
    const unsigned written[] = {0x3503,0x3500,0x3501,0x3502,0x350a,0x350b};
    for (unsigned i = 0; i < sizeof(written)/sizeof(written[0]); ++i) {
        reset_ov5640(); fail_write = written[i]; assert(camera_apply_fixed_exposure(read_reg, write_reg) == -1);
        assert(writes == i);
    }
    reset_ov5640(); fail_read = 0x3503; assert(camera_apply_fixed_exposure(read_reg, write_reg) == -1 && writes == 0);
}

static void reset_ov7725(void)
{
    memset(regs, 0, sizeof(regs)); writes = 0; fail_read = fail_write = 0xffff;
    regs[0x0d] = DART_OV7725_COM4_VAL;
    regs[0x11] = DART_OV7725_CLKRC_VAL;
}

static void test_ov7725_exposure(void)
{
    assert(DART_OV7725_EXPOSURE_LINES == 22);
    assert(DART_OV7725_EXPOSURE_NS == 1584000);
    /* 验证增益编码与解码（1/16x 单位 → OV7725 GAIN 寄存器） */
    assert(camera_ov7725_gain_reg(0u) == 0x00u && camera_ov7725_gain_q4(0x00u) == 16u);
    assert(camera_ov7725_gain_reg(16u) == 0x00u && camera_ov7725_gain_q4(0x00u) == 16u);
    assert(camera_ov7725_gain_reg(20u) == 0x04u && camera_ov7725_gain_q4(0x04u) == 20u);
    assert(camera_ov7725_gain_reg(24u) == 0x08u && camera_ov7725_gain_q4(0x08u) == 24u);
    assert(camera_ov7725_gain_reg(32u) == 0x10u && camera_ov7725_gain_q4(0x10u) == 32u);
    assert(camera_ov7725_gain_reg(48u) == 0x18u && camera_ov7725_gain_q4(0x18u) == 48u);
    assert(camera_ov7725_gain_reg(64u) == 0x30u && camera_ov7725_gain_q4(0x30u) == 64u);
    assert(camera_ov7725_gain_reg(128u) == 0x70u && camera_ov7725_gain_q4(0x70u) == 128u);
    assert(camera_ov7725_gain_reg(256u) == 0xF0u && camera_ov7725_gain_q4(0xF0u) == 256u);
    assert(camera_ov7725_gain_reg(600u) == 0xFFu && camera_ov7725_gain_q4(0xFFu) == 496u);

    for (unsigned mode = 0; mode < 256; ++mode) {
        reset_ov7725(); regs[0x13] = mode;
        regs[0x00] = 0xff; regs[0x08] = 0xff; regs[0x10] = 0xff;
        assert(camera_ov7725_apply_fixed_exposure(read_reg, write_reg) == 0);
        assert(regs[0x13] == (mode & ~0x05u) && writes == 4);
        assert(regs[0x08] == 0x00 && regs[0x10] == 22);
        assert(regs[0x00] == 0x10);
        assert(camera_ov7725_verify_fixed_exposure(read_reg) == 0);
        regs[0x13] |= 0x04u; /* 自动增益意外开启必须被检出。 */
        assert(camera_ov7725_verify_fixed_exposure(read_reg) == -1);
        regs[0x13] = (mode & ~0x05u) | 0x01u; /* 自动曝光意外开启必须被检出。 */
        assert(camera_ov7725_verify_fixed_exposure(read_reg) == -1);
    }

    const unsigned verify_regs[] = {0x0d, 0x11, 0x08, 0x10, 0x00, 0x13};
    for (unsigned i = 0; i < sizeof(verify_regs)/sizeof(verify_regs[0]); ++i) {
        reset_ov7725(); regs[0x13] = 0xFA;
        assert(camera_ov7725_apply_fixed_exposure(read_reg, write_reg) == 0);
        fail_read = verify_regs[i];
        assert(camera_ov7725_verify_fixed_exposure(read_reg) == -1);
        fail_read = 0xffff;
        if (verify_regs[i] == 0x13) regs[0x13] |= 0x01u;
        else regs[verify_regs[i]] ^= 1u;
        assert(camera_ov7725_verify_fixed_exposure(read_reg) == -1);
    }

    const unsigned written[] = {0x13, 0x08, 0x10, 0x00};
    for (unsigned i = 0; i < sizeof(written)/sizeof(written[0]); ++i) {
        reset_ov7725(); regs[0x13] = 0xFA;
        fail_write = written[i];
        assert(camera_ov7725_apply_fixed_exposure(read_reg, write_reg) == -1);
        assert(writes == i);
    }
    reset_ov7725(); fail_read = 0x13;
    assert(camera_ov7725_apply_fixed_exposure(read_reg, write_reg) == -1 && writes == 0);
}

/* 双模组 SCCB 自动探测仿真。 */
typedef struct {
    camera_sensor_t attached;
    uint8_t ov5640_rw;
    uint8_t ov7725_rw;
    int rw_readonly;
    unsigned glitch_on_read;
    unsigned read_count;
    unsigned reset_err_calls;
} mock_bus_t;

static mock_bus_t mock_bus;

static int mock_rd16(uint8_t addr, uint16_t reg)
{
    mock_bus.read_count++;
    if (mock_bus.attached != CAM_SENSOR_OV5640 || addr != DART_CAM_ADDR_OV5640) return -1;
    if (mock_bus.glitch_on_read && mock_bus.read_count == mock_bus.glitch_on_read) return 0x00;
    if (reg == DART_OV5640_REG_ID_HI) return (int)DART_OV5640_ID_HI;
    if (reg == DART_OV5640_REG_ID_LO) return (int)DART_OV5640_ID_LO;
    if (reg == DART_OV5640_REG_RWTEST) return (int)mock_bus.ov5640_rw;
    return 0;
}
static int mock_wr16(uint8_t addr, uint16_t reg, uint8_t val)
{
    if (mock_bus.attached != CAM_SENSOR_OV5640 || addr != DART_CAM_ADDR_OV5640) return -1;
    if (reg == DART_OV5640_REG_RWTEST && !mock_bus.rw_readonly) mock_bus.ov5640_rw = val;
    return 0;
}
static int mock_rd8(uint8_t addr, uint8_t reg)
{
    mock_bus.read_count++;
    if (mock_bus.attached != CAM_SENSOR_OV7725 || addr != DART_CAM_ADDR_OV7725) return -1;
    if (mock_bus.glitch_on_read && mock_bus.read_count == mock_bus.glitch_on_read) return 0x00;
    if (reg == DART_OV7725_REG_PID) return (int)DART_OV7725_PID;
    if (reg == DART_OV7725_REG_VER) return (int)DART_OV7725_VER;
    if (reg == DART_OV7725_REG_MIDH) return (int)DART_OV7725_MIDH;
    if (reg == DART_OV7725_REG_MIDL) return (int)DART_OV7725_MIDL;
    if (reg == DART_OV7725_REG_RWTEST) return (int)mock_bus.ov7725_rw;
    return 0;
}
static int mock_wr8(uint8_t addr, uint8_t reg, uint8_t val)
{
    if (mock_bus.attached != CAM_SENSOR_OV7725 || addr != DART_CAM_ADDR_OV7725) return -1;
    if (reg == DART_OV7725_REG_RWTEST && !mock_bus.rw_readonly) mock_bus.ov7725_rw = val;
    return 0;
}
static void mock_delay(uint32_t ms) { (void)ms; }
static void mock_reset_errors(void) { mock_bus.reset_err_calls++; }

static void test_dual_sensor_probe(void)
{
    const camera_probe_ops_t ops = {
        .read16 = mock_rd16, .write16 = mock_wr16,
        .read8 = mock_rd8, .write8 = mock_wr8,
        .delay_ms = mock_delay, .reset_errors = mock_reset_errors,
    };
    camera_probe_result_t res;

    /* 1. 连接 OV5640：直接命中 OV5640，读写回恢复原值，不触碰 OV7725。 */
    memset(&mock_bus, 0, sizeof(mock_bus));
    mock_bus.attached = CAM_SENSOR_OV5640;
    mock_bus.ov5640_rw = 0x12;
    assert(camera_probe_detect(&ops, 10u, 1u, &res) == CAM_SENSOR_OV5640);
    assert(res.id_matches == 10u && res.rw_ok == 1 && mock_bus.ov5640_rw == 0x12);
    assert(mock_bus.reset_err_calls == 0u);
    assert(strcmp(camera_sensor_name(res.sensor), "OV5640") == 0);

    /* 2. 连接 OV7725：OV5640 NACK 后清空错误计数并自动识别 OV7725 + 读写测试通过。 */
    memset(&mock_bus, 0, sizeof(mock_bus));
    mock_bus.attached = CAM_SENSOR_OV7725;
    mock_bus.ov7725_rw = 0x0A;
    assert(camera_probe_detect(&ops, 10u, 1u, &res) == CAM_SENSOR_OV7725);
    assert(res.id_matches == 10u && res.rw_ok == 1 && mock_bus.ov7725_rw == 0x0A);
    assert(res.mid_hi == 0x7F && res.mid_lo == 0xA2);
    assert(mock_bus.reset_err_calls == 1u);
    assert(strcmp(camera_sensor_name(res.sensor), "OV7725") == 0);

    /* 3. 无相机接入：返回 NONE。 */
    memset(&mock_bus, 0, sizeof(mock_bus));
    mock_bus.attached = CAM_SENSOR_NONE;
    assert(camera_probe_detect(&ops, 10u, 1u, &res) == CAM_SENSOR_NONE);
    assert(res.id_matches == 0u && res.rw_ok == 0);
    assert(strcmp(camera_sensor_name(res.sensor), "NONE") == 0);

    /* 4. OV7725 读写校验失败（写不进去）：check_rw=1 时必须拒绝，check_rw=0 时仅 ID 仍可识别。 */
    memset(&mock_bus, 0, sizeof(mock_bus));
    mock_bus.attached = CAM_SENSOR_OV7725;
    mock_bus.rw_readonly = 1;
    assert(camera_probe_detect(&ops, 10u, 1u, &res) == CAM_SENSOR_NONE);
    assert(res.id_matches == 10u && res.rw_ok == 0);
    assert(camera_probe_detect(&ops, 10u, 0u, &res) == CAM_SENSOR_OV7725);

    /* 5. 总线不稳定导致 10 次连续读 ID 中某次出错：拒绝识别。 */
    memset(&mock_bus, 0, sizeof(mock_bus));
    mock_bus.attached = CAM_SENSOR_OV7725;
    mock_bus.glitch_on_read = 7u; /* 第 1-2 次为 OV5640 NACK，后续为 OV7725 读 ID */
    assert(camera_probe_detect(&ops, 10u, 1u, &res) == CAM_SENSOR_NONE);
    assert(res.id_matches == 9u);
}

int main(void)
{
    test_ov5640_exposure();
    test_ov7725_exposure();
    test_dual_sensor_probe();
    puts("PASS: OV5640/OV7725 1.6ms exposure, fixed 2x gain, readback verification and dual-sensor probe");
    return 0;
}
