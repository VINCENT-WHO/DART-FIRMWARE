/* Continuous YUV422 frame queue supporting both OV5640 and OV7725 sensors.
 * 机载绿灯标注版：相机直接输出 320x240 YUV422（Y0CbY1Cr）原始像素流，
 * 由固件完成自动型号识别、检测、画圈标注与硬件 JPEG 编码后写入 AVI。 */
#include "stm32h7xx_hal.h"
#include "camera_perf.h"
#include "camera_slots.h"
#include "camera_exposure.h"
#include <string.h>
#include <stdio.h>
extern uint32_t board_micros(void);
/* AXI SRAM 帧缓冲区：2 个 YUV 帧 slot（每帧 320x240x2=153600 字节），
 * 其余空间由绿灯检测器（掩膜）与 JPEG 编码输出缓冲使用。 */
uint8_t camera_workspace[307200u] __attribute__((section(".camera_buffer"),aligned(32)));
/* D2 SRAM：1 个帧 slot 加 IMU 队列与检测工作区。 */
static uint8_t d2_workspace[153600u] __attribute__((section(".camera_d2"),aligned(32)));
#define CAPACITY (153600u)
/* 槽位登记见 camera_slots.h：处理端永远取最新拍完的帧，用不上的旧帧被淘汰。 */
static uint8_t *buffers[CAM_SLOT_COUNT];
static camera_slots slots;
static volatile unsigned active;
volatile uint32_t camera_frames,camera_drops,camera_errors,camera_invalid;
uint32_t camera_exposure_verified;
static DMA_HandleTypeDef pdma;
static unsigned configured;

typedef struct { uint16_t reg; uint8_t val; } cam_reg16_t;
typedef struct { uint8_t reg; uint8_t val; } cam_reg8_t;

static int wr(unsigned a,unsigned b){return camera_write_register(a,b);}
static int change(unsigned a,unsigned mask,unsigned v){
    int old=camera_read_register(a);
    return old<0?-1:wr(a,((unsigned)old&~mask)|(v&mask));
}
static int write_table16(const cam_reg16_t *t,unsigned n){
    int e=0;
    for(unsigned i=0;i<n;++i)e|=wr(t[i].reg,t[i].val);
    return e;
}
static int write_table8(const cam_reg8_t *t,unsigned n){
    int e=0;
    for(unsigned i=0;i<n;++i)e|=wr(t[i].reg,t[i].val);
    return e;
}

static int configure_ov5640(void){
    /* 保留板级已验证的 OV5640 320x240 YUV422（~50 fps）寄存器序列与写入顺序。 */
    static const cam_reg16_t pre_flip[]={
        {0x3008,0x42},{0x3039,0x00},{0x3034,0x1A},{0x3035,0x11},{0x3036,0x78},{0x3037,0x13},{0x3108,0x01},
        {0x3800,0x00},{0x3801,0x00},{0x3802,0x00},{0x3803,0x04},{0x3804,0x0A},{0x3805,0x3F},{0x3806,0x07},{0x3807,0x9F},
        {0x3808,0x01},{0x3809,0x40},{0x380A,0x00},{0x380B,0xF0},
        {0x380C,(uint8_t)(DART_CAMERA_HTS>>8)},{0x380D,(uint8_t)(DART_CAMERA_HTS&0xFFu)},
        {0x380E,0x03},{0x380F,0xF7},
        {0x3810,0x00},{0x3811,0x10},{0x3812,0x00},{0x3813,0x06},{0x3814,0x31},{0x3815,0x31},
        {0x3618,0x00},{0x3612,0x29},{0x3708,0x64},{0x3709,0x52},{0x370C,0x03},
    };
    /* YUV422（0x4300=0x30, 0x501F=0x00 → Y0CbY1Cr），撤销 JPEG 块时钟/使能。 */
    static const cam_reg16_t post_flip[]={
        {0x4300,0x30},{0x501F,0x00},{0x5001,0xA3},{0x3002,0x1C},{0x3006,0xC3},
        {0x4713,0x03},{0x4407,0x0C},{0x440E,0x00},{0x460B,0x37},{0x460C,0x22},
        {0x3824,0x04},{0x4740,0x23},
        {0x4602,0x01},{0x4603,0x40},{0x4604,0x00},{0x4605,0xF0},
        {0x4001,0x02},{0x4004,0x02},
    };
    /* AEC/AGC 关闭，快门和增益由 camera_exposure.h 固定；防频闪配置不再决定快门时长。 */
    static const cam_reg16_t post_aec[]={
        {0x3A02,(uint8_t)(DART_CAMERA_EXPOSURE_LINES>>8)},{0x3A03,(uint8_t)(DART_CAMERA_EXPOSURE_LINES&0xFFu)},
        {0x3A14,(uint8_t)(DART_CAMERA_EXPOSURE_LINES>>8)},{0x3A15,(uint8_t)(DART_CAMERA_EXPOSURE_LINES&0xFFu)},
        {0x3A08,0x01},{0x3A09,0xFB},{0x3A0A,0x01},{0x3A0B,0xA7},
        {0x3A0E,0x01},{0x3A0D,0x01},{0x350C,0x00},{0x350D,0x00},
    };
    int e=write_table16(pre_flip,(unsigned)(sizeof(pre_flip)/sizeof(pre_flip[0])));
    /* 翻转位（0x3820/0x3821 bit0）保留板级已验证组合；0x3821 bit5（JPEG 使能）清零。 */
    e|=change(0x3820,0x01,0x01);e|=change(0x3821,0x21,0x01);
    e|=write_table16(post_flip,(unsigned)(sizeof(post_flip)/sizeof(post_flip[0])));
    e|=change(0x3A00,0x04,0x00);
    e|=write_table16(post_aec,(unsigned)(sizeof(post_aec)/sizeof(post_aec[0])));
    e|=camera_apply_fixed_exposure(camera_read_register,camera_write_register);
    e|=wr(0x503D,0x00);e|=wr(0x3008,0x02);HAL_Delay(600);
    e|=camera_verify_fixed_exposure(camera_read_register);
    return e;
}

static int configure_ov7725(void){
    /* OV7725 320x240 QVGA YUV422（Y0CbY1Cr，24MHz XCLK → 16MHz PCLK，49.96 fps）。
     * - COM4(0x0D)=0x41 (4x PLL), CLKRC(0x11)=0x02 (div 6 → 16MHz), COM5(0x0E)=0x65 (AFR 关)
     * - COM7(0x12)=0x40 (QVGA + YUV), COM3(0x0C)=0x10 (SWAP_YUV → YUYV), DSP_Ctrl3(0x66)=0x00
     * - COM10(0x15)=0x02 (VSYNC 低脉冲消隐、HREF 高有效、PCLK 上升沿采样，对应 DCMI_CR_PCKPOL) */
    static const cam_reg8_t regs[]={
        {0x0D,DART_OV7725_COM4_VAL},{0x11,DART_OV7725_CLKRC_VAL},{0x0E,0x65},
        {0x12,0x40},{0x0C,(uint8_t)(0x10u|DART_OV7725_COM3_FLIP)},{0x15,0x02},
        {0x17,0x3F},{0x18,0x50},{0x19,0x03},{0x1A,0x78},{0x32,0x00},
        {0x29,0x50},{0x2C,0x78},{0x2A,0x00},{0x2B,0x00},{0x33,0x00},{0x34,0x00},
        {0x64,0xFF},{0x65,0x0F},{0x66,0x00},{0x67,0x00},
        {0x0F,0xC5},{0x14,0x11},{0x22,0x7F},{0x23,0x03},{0x24,0x75},{0x25,0x64},{0x26,0xA1},
        {0x3D,0x03},{0x42,0x7F},{0x4D,0x09},{0x63,0xE0},{0x6B,0xAA},{0xAC,0xFF},
        /* Gamma 曲线（OpenMV / esp32-camera 实测表） */
        {0x7E,0x0C},{0x7F,0x16},{0x80,0x2A},{0x81,0x4E},{0x82,0x61},{0x83,0x6F},
        {0x84,0x7B},{0x85,0x86},{0x86,0x8E},{0x87,0x97},{0x88,0xA4},{0x89,0xAF},
        {0x8A,0xC5},{0x8B,0xD7},{0x8C,0xE8},{0x8D,0x20},
        /* 边缘/去噪、色彩矩阵（保证绿灯色度分离）、亮度对比度与镜头阴影校正 */
        {0x90,0x05},{0x91,0x01},{0x92,0x03},{0x93,0x00},
        {0x94,0xB0},{0x95,0x9D},{0x96,0x13},{0x97,0x16},{0x98,0x7B},{0x99,0x91},{0x9A,0x1E},
        {0x9B,0x08},{0x9C,0x30},{0x9E,0x81},{0xA6,0x06},
        {0x4A,0x10},{0x49,0x10},{0x4B,0x14},{0x4C,0x17},{0x46,0x05},
        /* COM8：关闭 AGC(bit2) 与 AEC(bit0)，保留 AWB(bit1=1) 与 OV5640 策略一致。 */
        {0x13,0xFA},
    };
    int e=wr(0x12,0x80);HAL_Delay(5);
    e|=write_table8(regs,(unsigned)(sizeof(regs)/sizeof(regs[0])));
    e|=camera_ov7725_apply_fixed_exposure(camera_read_register,camera_write_register);
    HAL_Delay(300);
    e|=camera_ov7725_verify_fixed_exposure(camera_read_register);
    return e;
}

int camera_configure(void){
    configured=0;camera_exposure_verified=0;
    if(camera_perf_base())return -1;
    int e=-1;
    camera_sensor_t s=camera_detected_sensor();
    if(s==CAM_SENSOR_OV5640)e=configure_ov5640();
    else if(s==CAM_SENSOR_OV7725)e=configure_ov7725();
    camera_exposure_verified=(e==0);
    configured=(e==0);
    return e;
}

uint32_t camera_exposure_lines_active(void){
    return camera_detected_sensor()==CAM_SENSOR_OV7725?DART_OV7725_EXPOSURE_LINES:DART_CAMERA_EXPOSURE_LINES;
}
uint32_t camera_exposure_raw_active(void){
    return camera_detected_sensor()==CAM_SENSOR_OV7725?DART_OV7725_EXPOSURE_LINES:DART_CAMERA_EXPOSURE_RAW;
}
uint32_t camera_exposure_ns_active(void){
    return camera_detected_sensor()==CAM_SENSOR_OV7725?DART_OV7725_EXPOSURE_NS:DART_CAMERA_EXPOSURE_NS;
}
uint32_t camera_gain_q4_active(void){
    return camera_detected_sensor()==CAM_SENSOR_OV7725
        ?camera_ov7725_gain_q4(camera_ov7725_gain_reg(DART_CAMERA_GAIN_RAW))
        :DART_CAMERA_GAIN_RAW;
}

void camera_timing(void){
    static const uint16_t ov5640_regs[]={0x3034,0x3035,0x3036,0x3037,0x3108,
        0x3500,0x3501,0x3502,0x3503,0x350A,0x350B,0x350C,0x350D,
        0x380C,0x380D,0x380E,0x380F,0x3A00,0x3A02,0x3A03,
        0x3A08,0x3A09,0x3A0A,0x3A0B,0x3A0D,0x3A0E,0x3A14,0x3A15,0x460C,0x3824};
    static const uint16_t ov7725_regs[]={0x00,0x08,0x0A,0x0B,0x0C,0x0D,0x0E,0x10,0x11,
        0x12,0x13,0x15,0x17,0x18,0x19,0x1A,0x29,0x2C,0x32,0x33,0x34,0x65,0x66};
    camera_sensor_t s=camera_detected_sensor();
    const uint16_t *regs=(s==CAM_SENSOR_OV7725)?ov7725_regs:ov5640_regs;
    unsigned count=(s==CAM_SENSOR_OV7725)?(unsigned)(sizeof(ov7725_regs)/sizeof(ov7725_regs[0]))
                                         :(unsigned)(sizeof(ov5640_regs)/sizeof(ov5640_regs[0]));
    char line[64];
    snprintf(line,sizeof(line),"CAM TIMING sensor=%s\r\n",camera_sensor_name(s));bench_puts(line);
    for(unsigned i=0;i<count;i++){
        int value=camera_read_register(regs[i]);
        snprintf(line,sizeof(line),"CAM TIMING reg=%04X value=%d\r\n",(unsigned)regs[i],value);bench_puts(line);
    }
    bench_puts("CAM TIMING END\r\n");
}
static void dma_off(void){DMA2_Stream1->CR&=~DMA_SxCR_EN;uint32_t t=DWT->CYCCNT;while(DMA2_Stream1->CR&DMA_SxCR_EN)if((uint32_t)(DWT->CYCCNT-t)>SystemCoreClock/1000){camera_errors|=8;break;}}
static void arm(void){DMA2->LIFCR=0xF40;DMA2_Stream1->M0AR=(uint32_t)buffers[slots.current];DMA2_Stream1->NDTR=CAPACITY/4;__DMB();DMA2_Stream1->CR|=DMA_SxCR_EN;}
int perf_dma_irq(void){return active?1:0;}
int perf_dcmi_irq(void){
    if(!active)return 0;
    uint32_t f=DCMI->MISR;DCMI->ICR=f;
    if(f&DCMI_RIS_OVR_RIS)camera_errors|=1;
    if(f&DCMI_RIS_ERR_RIS)camera_errors|=2;
    if(f&DCMI_RIS_FRAME_RIS){
        camera_frames++;uint32_t t=DWT->CYCCNT;
        while((DCMI->SR&DCMI_SR_FNE)&&((uint32_t)(DWT->CYCCNT-t)<SystemCoreClock/10000)){}
        dma_off();__DSB();uint32_t n=(CAPACITY/4-DMA2_Stream1->NDTR)*4;
        /* YUV422 帧没有 JPEG SOI/EOI 标记可扫描：完整帧的判定条件就是 DMA
         * 恰好传满 320x240x2 字节；不足说明行同步丢失，按无效帧丢弃。 */
        if(n==CAPACITY){
            /* 交付这一帧；没有空闲槽时淘汰最旧的就绪帧。只有两种帧计入丢帧：
             * 这一帧没交付，或者它挤掉了一帧更旧的。处理中的槽不会被改写。 */
            if(cam_frame_complete(&slots,board_micros(),n)!=CAM_FRAME_PUBLISHED)camera_drops++;
        }else camera_invalid++;
        arm();
    }
    return 1;
}
int camera_start(void){
    if(!configured)return -1;
    __HAL_RCC_D2SRAM1_CLK_ENABLE();__HAL_RCC_D2SRAM2_CLK_ENABLE();__HAL_RCC_D2SRAM3_CLK_ENABLE();
    camera_perf_bus();buffers[0]=camera_workspace;buffers[1]=camera_workspace+CAPACITY;buffers[2]=d2_workspace;
    memset(&pdma,0,sizeof(pdma));pdma.Instance=DMA2_Stream1;pdma.Init.Request=DMA_REQUEST_DCMI;
    pdma.Init.Direction=DMA_PERIPH_TO_MEMORY;pdma.Init.MemInc=DMA_MINC_ENABLE;pdma.Init.PeriphInc=DMA_PINC_DISABLE;
    pdma.Init.PeriphDataAlignment=DMA_PDATAALIGN_WORD;pdma.Init.MemDataAlignment=DMA_MDATAALIGN_WORD;
    pdma.Init.Mode=DMA_NORMAL;pdma.Init.Priority=DMA_PRIORITY_VERY_HIGH;pdma.Init.FIFOMode=DMA_FIFOMODE_DISABLE;
    if(HAL_DMA_Init(&pdma)!=HAL_OK)return -1;
    DMA2_Stream1->PAR=(uint32_t)&DCMI->DR;
    DMA2_Stream1->CR&=~(DMA_SxCR_TCIE|DMA_SxCR_HTIE|DMA_SxCR_TEIE|DMA_SxCR_DMEIE);
    /* OV5640: 0x4740=0x23 → PCLK上升沿 + HREF低有效(HSPOL=1) + VSYNC低消隐(VSPOL=0)。
     * OV7725: COM10=0x02 → PCLK上升沿 + HREF高有效(HSPOL=0) + VSYNC低消隐(VSPOL=0)。 */
    DCMI->CR=(camera_detected_sensor()==CAM_SENSOR_OV7725)
        ?DCMI_CR_PCKPOL
        :(DCMI_CR_PCKPOL|DCMI_CR_HSPOL);
    DCMI->ICR=0x1F;DCMI->IER=DCMI_IER_FRAME_IE|DCMI_IER_OVR_IE|DCMI_IER_ERR_IE;
    camera_frames=camera_drops=camera_errors=camera_invalid=0;cam_slots_reset(&slots);
    active=1;arm();HAL_NVIC_SetPriority(DCMI_IRQn,2,0);HAL_NVIC_ClearPendingIRQ(DCMI_IRQn);HAL_NVIC_EnableIRQ(DCMI_IRQn);
    DCMI->CR|=DCMI_CR_ENABLE|DCMI_CR_CAPTURE;return 0;
}
void camera_stop(void){HAL_NVIC_DisableIRQ(DCMI_IRQn);DCMI->IER=0;DCMI->CR&=~(DCMI_CR_CAPTURE|DCMI_CR_ENABLE);dma_off();active=0;DCMI->ICR=0x1F;}
/* 取最新拍完的一帧：处理一帧远慢于相机出帧，排队最久的帧是过期画面。
 * 没有就绪帧返回 -1，调用方不应等待，直接做别的事再来取。 */
int camera_take(const uint8_t **bytes,uint32_t *length,uint32_t *time){
    uint32_t irq=__get_PRIMASK();__disable_irq();
    int slot=cam_take_newest(&slots,length,time);
    camera_drops+=slots.discarded;
    if(slot>=0)*bytes=buffers[slot];
    __set_PRIMASK(irq);return slot;
}
void camera_release(unsigned slot){cam_release(&slots,slot);}
