/* F103：读取 BMI088、向 H750 发送原始数据、保留手动串口调试。 */
#include "stm32f1xx.h"
#include "protocol.h"
#include "timebase.h"
#include "control_mode.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#define ACC_CS (1u<<14)
#define GYR_CS (1u<<12)
#define TX_SIZE 4096u
#define LINK_RX_SIZE 2048u
static volatile uint32_t ticks;
static volatile uint8_t pc_rx[256],link_rx[LINK_RX_SIZE],link_tx[TX_SIZE];
static volatile unsigned pc_h,pc_t,rx_h,rx_t,tx_h,tx_t;
static volatile uint32_t spi_errors,uart_errors,tx_drops,missed_ticks,sequence;
static volatile uint32_t link_rx_count,link_tx_count;
static volatile uint8_t last_rx[32];
static volatile unsigned sampling;
static unsigned accel_ok,gyro_ok,accel_id,gyro_id,pwm_on;
static f103_control control;
#if F103_ROLL_ENABLE && !DART_F103_DEBUG_MODE
/* 滚转速率闭环（PD）：u = kp·ωx + kd·dωx/dt，四路同向偏置。
 * D 项用低通差分估计角加速度：慢低通与快低通之差除以时间常数，
 * 再做一次平滑。触发前四路保持中立。 */
static int32_t roll_kp_q4=F103_ROLL_KP_Q4, roll_kd_q8=F103_ROLL_KD_Q8,
               roll_ki_q8=F103_ROLL_KI_Q8,
               roll_limit=F103_ROLL_LIMIT_US, roll_sign=F103_ROLL_SIGN;
static volatile int32_t roll_lp, roll_offset, roll_slow, roll_acc, roll_integ;
static volatile unsigned roll_armed, roll_above, roll_since_arm;
#endif
#if F103_GUIDE_ENABLE && !DART_F103_DEBUG_MODE
/* 导引（追踪法）内环：H750 每帧（约 40 Hz）下发一次俯仰/偏航角速度指令（0.1°/s），
 * 内环在这里用陀螺以 1kHz 闭环，再经 B⁺ 力矩分配成四路偏置。 */
static volatile int16_t guide_w[2];
static volatile uint32_t guide_us;
static volatile unsigned guide_on;
static int32_t guide_out[4];
static unsigned guide_prev_active;
#endif
static uint32_t led_state,led_received;
static dart_parser parser;
static uint32_t msg_seq;
void _init(void){} void _fini(void){}
void SysTick_Handler(void){ticks++;}
static uint32_t micros(void){
    uint32_t irq=__get_PRIMASK();__disable_irq();uint32_t ms=ticks,cycles=SysTick->VAL,load=SysTick->LOAD;
    if(SCB->ICSR&SCB_ICSR_PENDSTSET_Msk){ms++;cycles=SysTick->VAL;}
    __set_PRIMASK(irq);return dart_systick_micros(ms,load,cycles);
}
static void delay_us(uint32_t us){uint32_t begin=DWT->CYCCNT;while((uint32_t)(DWT->CYCCNT-begin)<us*(SystemCoreClock/1000000u)){} }
static void delay_ms(uint32_t ms){uint32_t start=ticks;while((uint32_t)(ticks-start)<ms){} }
static unsigned wait_bits(volatile uint32_t *r,uint32_t bits){for(unsigned n=0;n<1000000;n++)if((*r&bits)==bits)return 1;return 0;}
static void pin(GPIO_TypeDef *p,unsigned n,unsigned mode){volatile uint32_t *r=n<8?&p->CRL:&p->CRH;unsigned s=(n&7)*4;*r=(*r&~(15u<<s))|(mode<<s);}
static void clock_init(void){
    SystemCoreClock=8000000;RCC->CR|=RCC_CR_HSEON;
    if(wait_bits(&RCC->CR,RCC_CR_HSERDY)){
        FLASH->ACR=FLASH_ACR_PRFTBE|FLASH_ACR_LATENCY_2;
        RCC->CFGR=RCC_CFGR_PPRE1_DIV2|RCC_CFGR_ADCPRE_DIV6|RCC_CFGR_PLLSRC|RCC_CFGR_PLLMULL6;
        RCC->CR|=RCC_CR_PLLON;if(wait_bits(&RCC->CR,RCC_CR_PLLRDY)){
            RCC->CFGR|=RCC_CFGR_SW_PLL;if(wait_bits(&RCC->CFGR,RCC_CFGR_SWS_PLL))SystemCoreClock=72000000;
        }
    }
    if(SystemCoreClock!=72000000){RCC->CFGR=0;RCC->CR&=~RCC_CR_PLLON;}
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;DWT->CYCCNT=0;
    SysTick_Config(SystemCoreClock/1000);NVIC_SetPriority(SysTick_IRQn,0);
}
static void pc_write(const char *s){while(*s){uint32_t t=micros();while(!(USART3->SR&USART_SR_TXE))if((uint32_t)(micros()-t)>5000){uart_errors++;return;}USART3->DR=(uint8_t)*s++;}}
static void report(const char *fmt,...){char s[220];va_list ap;va_start(ap,fmt);vsnprintf(s,sizeof(s),fmt,ap);va_end(ap);pc_write(s);}
static int packet(uint8_t type,const void *p,unsigned n){
    uint8_t wire[DART_WIRE_MAX];unsigned count=(unsigned)dart_encode(type,msg_seq++,p,n,wire);
    if(!count)return 0;
    uint32_t irq=__get_PRIMASK();__disable_irq();unsigned free=(tx_t-tx_h-1u)&(TX_SIZE-1u);
    if(count>free){tx_drops++;__set_PRIMASK(irq);return 0;}
    for(unsigned i=0;i<count;i++){link_tx[tx_h]=wire[i];tx_h=(tx_h+1u)&(TX_SIZE-1u);}
    __DMB();USART1->CR1|=USART_CR1_TXEIE;__set_PRIMASK(irq);return 1;
}
static void link_text(uint8_t type,const char *s){packet(type,s,(unsigned)strlen(s));}
void USART1_IRQHandler(void){
    uint32_t f=USART1->SR;
    if(f&(USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)){
        uint8_t b=(uint8_t)USART1->DR;if(f&(USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE))uart_errors++;
        if(f&USART_SR_RXNE){last_rx[link_rx_count&31]=b;link_rx_count++;unsigned next=(rx_h+1)&(LINK_RX_SIZE-1);if(next==rx_t)uart_errors++;else{link_rx[rx_h]=b;rx_h=next;}}
    }
    if((f&USART_SR_TXE)&&(USART1->CR1&USART_CR1_TXEIE)){
        if(tx_t!=tx_h){USART1->DR=link_tx[tx_t];link_tx_count++;tx_t=(tx_t+1)&(TX_SIZE-1);}else USART1->CR1&=~USART_CR1_TXEIE;
    }
}
void USART3_IRQHandler(void){
    uint32_t f=USART3->SR;if(f&(USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)){
        uint8_t b=(uint8_t)USART3->DR;if(f&(USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE))uart_errors++;
        if(f&USART_SR_RXNE){unsigned next=(pc_h+1)&255;if(next==pc_t)uart_errors++;else{pc_rx[pc_h]=b;pc_h=next;}}
    }
}
static void board_init(void){
    RCC->APB2ENR|=RCC_APB2ENR_AFIOEN|RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_USART1EN|RCC_APB2ENR_SPI1EN;
    RCC->APB1ENR|=RCC_APB1ENR_USART3EN|RCC_APB1ENR_TIM2EN|RCC_APB1ENR_TIM3EN;
    AFIO->MAPR=AFIO_MAPR_SWJ_CFG_JTAGDISABLE|AFIO_MAPR_SPI1_REMAP;
    for(unsigned i=0;i<4;i++)pin(GPIOA,i,4);
    GPIOA->BSRR=(1u<<4)|(1u<<5)|(1u<<6);for(unsigned i=4;i<7;i++)pin(GPIOA,i,2);
    GPIOB->BSRR=ACC_CS|GYR_CS;pin(GPIOB,12,2);pin(GPIOB,14,2);
    pin(GPIOB,3,11);pin(GPIOB,4,4);pin(GPIOB,5,11);pin(GPIOB,13,4);pin(GPIOB,15,4);
    SPI1->CR1=SPI_CR1_MSTR|SPI_CR1_SSM|SPI_CR1_SSI|SPI_CR1_BR_1|SPI_CR1_SPE; /* /8 =9MHz */
    pin(GPIOB,10,11);pin(GPIOB,11,4);
    uint32_t apb1=SystemCoreClock==72000000?36000000:SystemCoreClock;
    USART3->BRR=(apb1+57600)/115200;USART3->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
    pin(GPIOA,9,11);pin(GPIOA,10,4);
    USART1->BRR=(SystemCoreClock+460800)/921600;USART1->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
    /* At 921600 baud a byte arrives every10.8us. Link service must preempt
       the SPI sampling ISR to avoid losing SYNC/STOP packets. */
    NVIC_SetPriority(USART1_IRQn,0);NVIC_EnableIRQ(USART1_IRQn);NVIC_SetPriority(USART3_IRQn,3);NVIC_EnableIRQ(USART3_IRQn);
    TIM3->PSC=SystemCoreClock/1000000-1;TIM3->ARR=999;TIM3->EGR=TIM_EGR_UG;TIM3->SR=0;
    TIM3->DIER=TIM_DIER_UIE;NVIC_SetPriority(TIM3_IRQn,1);NVIC_EnableIRQ(TIM3_IRQn);
}
static int spi_wait(uint32_t mask,unsigned set){uint32_t t=DWT->CYCCNT;while(((SPI1->SR&mask)!=0)!=set)if((uint32_t)(DWT->CYCCNT-t)>SystemCoreClock/20000){spi_errors++;return 0;}return 1;}
static uint8_t xfer(uint8_t v){if(!spi_wait(SPI_SR_TXE,1))return 255;*(volatile uint8_t*)&SPI1->DR=v;if(!spi_wait(SPI_SR_RXNE,1))return 255;return *(volatile uint8_t*)&SPI1->DR;}
static void imu_read(uint32_t cs,uint8_t reg,uint8_t *b,unsigned n){GPIOB->BRR=cs;delay_us(1);xfer(reg|128);if(cs==ACC_CS)xfer(0);for(unsigned i=0;i<n;i++)b[i]=xfer(0);spi_wait(SPI_SR_BSY,0);GPIOB->BSRR=cs;delay_us(1);}
static uint8_t reg(uint32_t cs,uint8_t r){uint8_t v;imu_read(cs,r,&v,1);return v;}
static void wr(uint32_t cs,uint8_t r,uint8_t v){GPIOB->BRR=cs;delay_us(1);xfer(r&127);xfer(v);spi_wait(SPI_SR_BSY,0);GPIOB->BSRR=cs;delay_ms(2);}
static void imu_init(void){
    delay_ms(100);reg(ACC_CS,0);delay_ms(5);accel_id=reg(ACC_CS,0);gyro_id=reg(GYR_CS,0);
    if(accel_id==0x1E){wr(ACC_CS,0x7E,0xB6);delay_ms(50);reg(ACC_CS,0);delay_ms(5);wr(ACC_CS,0x7C,0);delay_ms(5);wr(ACC_CS,0x7D,4);delay_ms(50);wr(ACC_CS,0x40,0xAC);wr(ACC_CS,0x41,3);accel_ok=reg(ACC_CS,0)==0x1E&&reg(ACC_CS,0x40)==0xAC&&(reg(ACC_CS,0x41)&3)==3;}
    if(gyro_id==0x0F){wr(GYR_CS,0x14,0xB6);delay_ms(50);wr(GYR_CS,0x11,0);delay_ms(50);wr(GYR_CS,0x0F,0);wr(GYR_CS,0x10,2);wr(GYR_CS,0x15,0x80);gyro_ok=reg(GYR_CS,0)==0x0F&&(reg(GYR_CS,0x10)&7)==2;}
}
static int16_t s16(const uint8_t *p){return (int16_t)(p[0]|((uint16_t)p[1]<<8));}
void TIM3_IRQHandler(void){
    TIM3->SR=0;if(!sampling)return;
    dart_imu s={0};uint8_t b[9];uint32_t before=spi_errors,start=micros();
    s.time_us=start;s.sequence=sequence++;s.missed_ticks=missed_ticks;
    if(gyro_ok){uint8_t fresh=reg(GYR_CS,0x0A);imu_read(GYR_CS,2,b,6);for(unsigned i=0;i<3;i++)s.gyro[i]=s16(b+i*2);s.flags|=IMU_GYRO_VALID;if(fresh&128)s.flags|=IMU_GYRO_FRESH;}
    if(accel_ok){uint8_t fresh=reg(ACC_CS,3);imu_read(ACC_CS,0x12,b,9);for(unsigned i=0;i<3;i++)s.accel[i]=s16(b+i*2);s.accel_sensor_time=b[6]|((uint32_t)b[7]<<8)|((uint32_t)b[8]<<16);s.flags|=IMU_ACCEL_VALID;if(fresh&128)s.flags|=IMU_ACCEL_FRESH;}
    if(before!=spi_errors){s.flags=IMU_SPI_ERROR;}
    /* 手动调试只采集 IMU；任何自动控制都不能覆盖串口设定的 PWM。 */
#if !DART_F103_DEBUG_MODE
    /* 导引优先（编译开关 F103_GUIDE_ENABLE）：收到 H750 的角速度指令就接管；
     * F103_ROLL_ENABLE 决定是否保留滚转环作为兜底/前段控制。 */
#if F103_GUIDE_ENABLE
    unsigned guide_now = guide_on && (uint32_t)(micros() - guide_us) < F103_GUIDE_TIMEOUT_US;
#else
    unsigned guide_now = 0;
#endif
#if F103_GUIDE_TEST
    /* 台架观测：不看包，直接用固定指令驱动，方便确认方向和量级。 */
    guide_now = 1;
    guide_w[0] = F103_GUIDE_TEST_WY10;
    guide_w[1] = F103_GUIDE_TEST_WZ10;
#endif
    /* H750 报 DONE（LED 5）= 录制与保存都已结束：四路回中立，导引和滚转都停。 */
    unsigned done_now = (led_state == 5u);
#if F103_ROLL_ENABLE
    /* 触发后的毫秒计数放在分支之外累加，保证积分投入时刻（200 ms）的判定
     * 与导引是否已接管无关。 */
    if(roll_armed && roll_since_arm<100000u) roll_since_arm++;
#endif
#if F103_GUIDE_ENABLE
    if(guide_now && !done_now){
        /* 导引内环（1 kHz，力矩分配版）：
         *   α = Kw·Δω → M = I·α → δ = B⁺·M / (V/17)² → µs = 15δ
         * B⁺ 来自 CFD（17 m/s），系数表已含 15µs/° 与惯量，单位 0.01µs 每 0.1°/s。 */
        /* 舵位（尾视）：ch1 左上、ch2 左下、ch3 右下、ch4 右上。
         * 符号按手持实测修正（2026-12-12）：俯仰时上面两片（ch1/ch4）转反、
         * 偏航时左边两片（ch1/ch2）转反，已分别翻转这两组。
         * 俯仰模式 [−,+,−,+]、偏航模式 [−,+,+,−]，两行仍正交。 */
        static const int32_t bq[4][2] = {   /* [片][俯仰, 偏航] */
            { -20096, -22670 },              /* 1 号 左上 */
            {  21744,  20953 },              /* 2 号 左下 */
            { -20096,  22670 },              /* 3 号 右下 */
            {  21744, -20953 },              /* 4 号 右上 */
        };
        int32_t wy10=((int32_t)s.gyro[1]*5000)/32768;
        int32_t wz10=((int32_t)s.gyro[2]*5000)/32768;
        int32_t ep=((int32_t)guide_w[0]-wy10)*F103_GUIDE_SIGN_PITCH;
        int32_t ey=((int32_t)guide_w[1]-wz10)*F103_GUIDE_SIGN_YAW;
        /* 速度调度：B ∝ V²，所以舵偏除以 (V/17)²；V10 单位 0.1 m/s。 */
        uint32_t kq8=(uint32_t)F103_GUIDE_V10*F103_GUIDE_V10*256u/(170u*170u);
        if(!kq8)kq8=1;
        if(!guide_prev_active){ for(unsigned i=0;i<4;i++) guide_out[i]=0; }
        volatile uint32_t *cc=&TIM2->CCR1;
        for(unsigned i=0;i<4;i++){
            /* 俯仰、偏航分开加增益：符号表（bq）不动，偏航用 Kw_yaw 补偿。 */
            int32_t u100=((bq[i][0]*ep)>>16)*(F103_GUIDE_KW_PITCH_Q4)/16
                        +((bq[i][1]*ey)>>16)*(F103_GUIDE_KW_YAW_Q4)/16;   /* 0.01 µs */
            u100=(u100*256)/(int32_t)kq8;                    /* ÷(V/17)² */
            int32_t v=u100/100;                              /* µs */
            if(v>F103_GUIDE_MAX_US)v=F103_GUIDE_MAX_US; else if(v<-F103_GUIDE_MAX_US)v=-F103_GUIDE_MAX_US;
            int32_t d=v-guide_out[i];
            if(d>F103_GUIDE_SLEW_US)d=F103_GUIDE_SLEW_US; else if(d<-F103_GUIDE_SLEW_US)d=-F103_GUIDE_SLEW_US;
            guide_out[i]+=d;
            int32_t p=(int32_t)control.pulses[i]+guide_out[i];
            if(p<1000)p=1000; else if(p>2000)p=2000;
            cc[i]=(uint32_t)p;
        }
    }
#endif
    /* DONE 之后：四路锁中立，不再进入任何控制。 */
    if(done_now){
        volatile uint32_t *cc=&TIM2->CCR1;
        for(unsigned i=0;i<4;i++) cc[i]=control.pulses[i];
    }
    /* 滚转速率闭环（PD）：u = kp·ωx + kd·dωx/dt，四路同向偏置；触发前保持中立。
     * D 项 = (快低通 − 慢低通) / τ，等价于对 ωx 做一阶滤波后的微分。
     * CCR 带预装载，下个 PWM 周期生效。F103_ROLL_ENABLE=0 时整段编译掉。 */
#if F103_ROLL_ENABLE
    if(!guide_now && !done_now && gyro_ok&&pwm_on){
        int32_t wx10=((int32_t)s.gyro[0]*5000)/32768; /* ±500°/s，0.1°/s 单位 */
        if(!roll_armed){
            /* 触发判据与记录程序一致：X 轴（机体长轴）加速度绝对值 >3g，连续 20ms。
             * ±24g 量程对应 32768 LSB，3g = 4096 LSB。 */
            if(accel_ok){
                int32_t ax=s.accel[0];
                if(ax<0)ax=-ax;
                if(ax>F103_TRIGGER_AXIS_LSB){ if(roll_above<1000u)roll_above++; } else roll_above=0;
                if(roll_above>=20u){
                    roll_armed=1;roll_since_arm=0;
                    roll_lp=0;roll_slow=0;roll_acc=0;roll_integ=0;
                }
            }
        }else{
            roll_lp+=(wx10-roll_lp)>>F103_ROLL_LPF_SHIFT;             /* 速率快低通 */
            roll_slow+=(roll_lp-roll_slow)>>F103_ROLL_DIFF_SHIFT;      /* 速率慢低通 */
            /* 一阶低通的稳态差 = τ·dω/dt，τ = 2^DIFF_SHIFT ms。 */
            int32_t acc=(roll_lp-roll_slow)*1000/(1<<F103_ROLL_DIFF_SHIFT);
            roll_acc+=(acc-roll_acc)>>F103_ROLL_ACC_SHIFT;             /* 加速度平滑 */
            if(roll_acc>F103_ROLL_ACC_LIMIT)roll_acc=F103_ROLL_ACC_LIMIT;
            else if(roll_acc<-F103_ROLL_ACC_LIMIT)roll_acc=-F103_ROLL_ACC_LIMIT;
            int32_t up=(roll_lp*roll_kp_q4)/160;       /* 比例项，µs */
            int32_t ud=(roll_acc*roll_kd_q8)/256;      /* 微分项，µs */
            /* 积分：触发 200ms 后投入；输出饱和且误差同向时冻结。 */
            if(roll_since_arm>F103_ROLL_INT_DELAY_MS){
                int32_t sat=0,pu=up+ud;
                if(pu>=roll_limit)sat=1; else if(pu<=-roll_limit)sat=-1;
                if(!((sat>0&&wx10>0)||(sat<0&&wx10<0))){
                    roll_integ+=wx10;
                    if(roll_integ>F103_ROLL_INT_LIMIT)roll_integ=F103_ROLL_INT_LIMIT;
                    else if(roll_integ<-F103_ROLL_INT_LIMIT)roll_integ=-F103_ROLL_INT_LIMIT;
                }
            }
            int32_t ui=(roll_integ*roll_ki_q8)/2560000; /* 积分项，µs */
            int32_t u=(up+ud+ui)*roll_sign;
            if(u>roll_limit)u=roll_limit; else if(u<-roll_limit)u=-roll_limit;
            roll_offset=u;
            volatile uint32_t *cc=&TIM2->CCR1;
            for(unsigned i=0;i<4;i++){
                int32_t v=(int32_t)control.pulses[i]+u;
                if(v<1000)v=1000; else if(v>2000)v=2000;
                cc[i]=(uint32_t)v;
            }
        }
    }
#endif
#if F103_GUIDE_ENABLE
    guide_prev_active=guide_now;
#endif
#endif /* !DART_F103_DEBUG_MODE */
    if((uint32_t)(micros()-start)>800){s.flags|=IMU_SCHEDULE_LATE;missed_ticks++;}
    packet(DART_IMU,&s,sizeof(s));
    if(TIM3->SR&TIM_SR_UIF)missed_ticks++;
}
static unsigned imu_ready(void){return accel_ok&&gyro_ok&&SystemCoreClock==72000000;}
static void sampling_set(unsigned on){
    on=on&&imu_ready();if(on==sampling)return;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    TIM3->CR1=0;sampling=0;TIM3->CNT=0;TIM3->SR=0;NVIC_ClearPendingIRQ(TIM3_IRQn);
    if(on){sampling=1;TIM3->CR1=TIM_CR1_CEN;}
    __set_PRIMASK(irq);
    /* sequence/missed_ticks自上电累计，H750会话请求不重置流序号。 */
}
static void pwm_set(unsigned on){
    if(on==pwm_on)return;
    if(!on){TIM2->CR1=TIM2->CCER=0;for(unsigned i=0;i<4;i++)pin(GPIOA,i,4);pwm_on=0;return;}
    TIM2->PSC=SystemCoreClock/1000000-1;TIM2->ARR=19999;
    TIM2->CCMR1=TIM_CCMR1_OC1M_1|TIM_CCMR1_OC1M_2|TIM_CCMR1_OC1PE|TIM_CCMR1_OC2M_1|TIM_CCMR1_OC2M_2|TIM_CCMR1_OC2PE;
    TIM2->CCMR2=TIM_CCMR2_OC3M_1|TIM_CCMR2_OC3M_2|TIM_CCMR2_OC3PE|TIM_CCMR2_OC4M_1|TIM_CCMR2_OC4M_2|TIM_CCMR2_OC4PE;
    volatile uint32_t *cc=&TIM2->CCR1;for(unsigned i=0;i<4;i++){cc[i]=control.pulses[i];pin(GPIOA,i,11);}
    TIM2->EGR=TIM_EGR_UG;TIM2->SR=0;TIM2->CCER=TIM_CCER_CC1E|TIM_CCER_CC2E|TIM_CCER_CC3E|TIM_CCER_CC4E;TIM2->CR1=TIM_CR1_ARPE|TIM_CR1_CEN;pwm_on=1;
}
static void apply_control(void){pwm_set(control.pwm_requested);sampling_set(control.imu_requested);}
static void process_link(void){
    while(rx_t!=rx_h){uint8_t b=link_rx[rx_t];rx_t=(rx_t+1)&(LINK_RX_SIZE-1);dart_packet p;if(dart_parse(&parser,b,&p)!=1)continue;
        if(p.type==DART_REPLY){char text[DART_PAYLOAD_MAX+1];memcpy(text,p.data,p.length);text[p.length]=0;report("H7: %s\r\n",text);}
        else if(p.type==DART_COMMAND){char text[DART_PAYLOAD_MAX+1];memcpy(text,p.data,p.length);text[p.length]=0;
            const char *response=f103_control_imu(&control,text,imu_ready(),ticks);
            if(response){apply_control();link_text(DART_REPLY,response);}
            else if(!strncmp(text,"MODE ",5))link_text(DART_REPLY,"ERR MODE FIXED BY FIRMWARE");
            else if(!strncmp(text,"PWM ",4))link_text(DART_REPLY,"ERR PC COMMAND ONLY");
            else if(!strncmp(text,"LED ",4)){led_state=(uint32_t)strtoul(text+4,NULL,10);led_received=ticks;}
        }else if(p.type==DART_SYNC&&p.length==4){uint8_t reply[8];memcpy(reply,p.data,4);dart_put32(reply+4,micros());packet(DART_SYNC,reply,8);}
#if F103_GUIDE_ENABLE && !DART_F103_DEBUG_MODE
        else if(p.type==DART_GUIDE&&p.length==4){
            /* 角速度指令：int16 wy10、int16 wz10（0.1°/s）。收到即接管，100ms 无新包退出。 */
            int16_t w[2];memcpy(w,p.data,4);
            guide_w[0]=w[0];guide_w[1]=w[1];
            guide_us=micros();guide_on=1;
        }
#endif
    }
}
static void status(void){
    report("DART F103 v=" F103_FIRMWARE_VERSION " mode=%s mode_id=%u active=%u pwm=%u watch=%u\r\n",
        control.mode==F103_MODE_NORMAL?"NORMAL":"DEBUG",(unsigned)control.mode,sampling,pwm_on,control.watching);
    report("IMU clk=%lu aid=%02X gid=%02X acc=%u gyro=%u samples=%lu late=%lu\r\n",
        (unsigned long)SystemCoreClock,accel_id,gyro_id,accel_ok,gyro_ok,(unsigned long)sequence,(unsigned long)missed_ticks);
    report("ERR txdrop=%lu spierr=%lu uarterr=%lu crc=%lu\r\n",(unsigned long)tx_drops,
        (unsigned long)spi_errors,(unsigned long)uart_errors,(unsigned long)parser.errors);
    report("PWM us=%lu,%lu,%lu,%lu timeout_ms=%u\r\n",(unsigned long)control.pulses[0],
        (unsigned long)control.pulses[1],(unsigned long)control.pulses[2],(unsigned long)control.pulses[3],
        control.mode==F103_MODE_DEBUG?3000u:0u);
#if F103_GUIDE_ENABLE && !DART_F103_DEBUG_MODE
    unsigned guide_now_status = guide_on && (uint32_t)(micros() - guide_us) < F103_GUIDE_TIMEOUT_US;
    report("GUIDE on=%u wy=%d wz=%d off=%ld,%ld,%ld,%ld\r\n",(unsigned)guide_now_status,
        (int)guide_w[0],(int)guide_w[1],(long)guide_out[0],(long)guide_out[1],
        (long)guide_out[2],(long)guide_out[3]);
#endif
#if DART_F103_DEBUG_MODE
    pc_write("DEBUG manual_pwm=1\r\n");
#endif
}

static void update_led(void){
    /* 共阳 RGB 低电平点亮。PA5 为绿灯；其它支路颜色以实物为准。
       状态：1=准备慢闪，2=就绪常亮，3=记录快闪，4=整理文件双闪，
       5=完成慢闪，6=故障三闪（红），7=USB读卡（蓝），8=H750失联（红单闪）。 */
    unsigned state=led_state;
    if((uint32_t)(ticks-led_received)>3500)state=8;   /* 心跳超时：红单闪，区别于故障三闪 */
    uint32_t phase=ticks%2000u;unsigned pin_number=5,on=0;
    if(state==1)on=phase<250;
    else if(state==2)on=1;
    else if(state==3)on=(ticks%200u)<100;
    else if(state==4)on=phase<100||(phase>=200&&phase<300);
    else if(state==5)on=phase<1000;
    else if(state==6){pin_number=4;on=phase<100||(phase>=200&&phase<300)||(phase>=400&&phase<500);}
    else if(state==8){pin_number=4;on=phase<1000;}   /* 失联：1 秒亮 1 秒灭 */
    else if(state==7){pin_number=6;on=1;}
    GPIOA->BSRR=(1u<<4)|(1u<<5)|(1u<<6);
    if(on)GPIOA->BRR=1u<<pin_number;
}
static void command(char *s){
    unsigned ch,us;char tail;
    if(!strncmp(s,"PING ",5))report("PONG %s\r\n",s+5);
    else if(!strcmp(s,"STATUS"))status();
    else if(!strncmp(s,"MODE ",5))pc_write("ERR MODE FIXED BY FIRMWARE\r\n");
    else if(!strcmp(s,"LINK DIAG")){report("LINK tx=%lu rx=%lu crc=%lu sr=%08lX brr=%lu\r\n",(unsigned long)link_tx_count,(unsigned long)link_rx_count,(unsigned long)parser.errors,(unsigned long)USART1->SR,(unsigned long)USART1->BRR);char hex[65];unsigned count=link_rx_count<32?link_rx_count:32;for(unsigned i=0;i<count;i++)snprintf(hex+i*2,3,"%02X",last_rx[(link_rx_count-count+i)&31]);hex[count*2]=0;report("LINK LAST %s\r\n",hex);}
    else if(!strcmp(s,"PWM OFF")||!strcmp(s,"PWM ON")||!strcmp(s,"PWM KEEP")){
        unsigned keep=!strcmp(s,"PWM KEEP"),on=keep?control.pwm_requested:!strcmp(s,"PWM ON");
        if(!f103_control_pwm(&control,on,ticks))pc_write("ERR DEBUG MODE REQUIRED\r\n");
        else{apply_control();pc_write(keep?"OK KEEP\r\n":on?"OK PWM ON timeout=3000ms\r\n":"OK PWM OFF\r\n");}
    }
    else if(sscanf(s,"PWM %u %u %c",&ch,&us,&tail)==2&&ch>=1&&ch<=4&&us>=1000&&us<=2000){
        if(!f103_control_pulse(&control,ch,us,ticks))pc_write("ERR DEBUG MODE REQUIRED\r\n");
        else{(&TIM2->CCR1)[ch-1]=us;pc_write("OK PWM SET\r\n");}
    }
    else if(!strcmp(s,"IMU START")||!strcmp(s,"IMU WATCH")||!strcmp(s,"IMU STOP")){
        const char *response=f103_control_imu(&control,s,imu_ready(),ticks);apply_control();report("%s\r\n",response);
    }
    else if(!strncmp(s,"H7 ",3)&&strlen(s+3)<=DART_PAYLOAD_MAX){link_text(DART_COMMAND,s+3);pc_write("OK H7 TX\r\n");}
    else pc_write("COMMANDS STATUS IMU START/WATCH/STOP PWM ON/OFF/KEEP/<ch> <us> H7 <command>\r\n");
}
int main(void){
    clock_init();board_init();f103_control_init(&control,F103_BOOT_MODE);imu_init();apply_control();
    pc_write("BOOT Dart F103 " F103_FIRMWARE_VERSION "; link=921600; PWM/IMU mode fixed by firmware\r\n");status();
    char line[96];unsigned n=0,discard=0;uint32_t heartbeat=0;
    for(;;){process_link();while(pc_t!=pc_h){char c=(char)pc_rx[pc_t];pc_t=(pc_t+1)&255;if(c=='\r')continue;if(c=='\n'){if(!discard){line[n]=0;command(line);}n=discard=0;}else if(n<sizeof(line)-1&&!discard)line[n++]=c;else discard=1;}
        unsigned expired=f103_control_poll(&control,ticks);apply_control();
        if(expired&F103_PWM_EXPIRED)pc_write("EVENT PWM TIMEOUT\r\n");
        update_led();
        if(expired&F103_IMU_EXPIRED){link_text(DART_REPLY,"IMU STOPPED");pc_write("EVENT IMU SESSION TIMEOUT\r\n");}
        if((uint32_t)(ticks-heartbeat)>1000){heartbeat=ticks;link_text(DART_REPLY,"F103 ALIVE");}
    }
}
