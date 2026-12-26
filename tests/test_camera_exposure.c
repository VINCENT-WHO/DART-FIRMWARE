/* 验证曝光/固定2x增益的寄存器配置及失败传播，不代替板端测量。 */
#include "camera_exposure.h"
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
static void reset(void)
{
    memset(regs,0,sizeof(regs));writes=0;fail_read=fail_write=0xffff;
    regs[0x3034]=0x1a;regs[0x3035]=0x11;regs[0x3036]=0x78;
    regs[0x3037]=0x13;regs[0x3108]=1;
    regs[0x380c]=DART_CAMERA_HTS>>8;regs[0x380d]=DART_CAMERA_HTS&255;
}
int main(void)
{
    assert(DART_CAMERA_EXPOSURE_US==1600);
    assert(DART_CAMERA_EXPOSURE_LINES==81);
    assert(DART_CAMERA_EXPOSURE_RAW==0x510);
    assert(DART_CAMERA_EXPOSURE_NS==1596375);
    assert(DART_CAMERA_GAIN_RAW==0x20);
    for (unsigned mode=0; mode<256; ++mode) {
        reset();regs[0x3503]=mode;
        regs[0x350a]=3;regs[0x350b]=0xff; /* 先前自动增益不能残留。 */
        assert(camera_apply_fixed_exposure(read_reg,write_reg)==0);
        assert(regs[0x3503]==(mode|3u) && writes==6);
        assert(regs[0x3500]==0 && regs[0x3501]==0x05 && regs[0x3502]==0x10);
        assert(regs[0x350a]==0 && regs[0x350b]==0x20);
        assert(camera_verify_fixed_exposure(read_reg)==0);
        regs[0x3503]&=~2u; /* 自动增益意外重启必须被回读检查发现。 */
        assert(camera_verify_fixed_exposure(read_reg)==-1);
    }
    const unsigned verify_regs[]={0x3034,0x3035,0x3036,0x3037,0x3108,0x380c,0x380d,0x3500,0x3501,0x3502,0x3503,0x350a,0x350b};
    for (unsigned i=0;i<sizeof(verify_regs)/sizeof(verify_regs[0]);++i) {
        reset();assert(camera_apply_fixed_exposure(read_reg,write_reg)==0);
        fail_read=verify_regs[i];assert(camera_verify_fixed_exposure(read_reg)==-1);
        fail_read=0xffff;regs[verify_regs[i]]^=1;
        assert(camera_verify_fixed_exposure(read_reg)==-1);
    }
    const unsigned written[]={0x3503,0x3500,0x3501,0x3502,0x350a,0x350b};
    for(unsigned i=0;i<sizeof(written)/sizeof(written[0]);++i) {
        reset();fail_write=written[i];assert(camera_apply_fixed_exposure(read_reg,write_reg)==-1);
        assert(writes==i);
    }
    reset();fail_read=0x3503;assert(camera_apply_fixed_exposure(read_reg,write_reg)==-1 && writes==0);
    puts("PASS: 1.6ms exposure/fixed 2x gain/manual bits preserved/register readback/failure propagation");
    return 0;
}
