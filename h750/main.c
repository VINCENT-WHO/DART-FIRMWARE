/* H750 自动记录器：上电准备 -> 加速度触发 -> 记录10秒 -> 生成可读文件。
 * 相机、TF 均在触发前完成初始化；除记录外还负责导引外环（追踪法），
 * 自动录像默认在触发 0.7 s 后启动视觉，0.8 s 起允许下发导引，舵面内环在 F103 上执行。
 */
#include "stm32h7xx_hal.h"
#include "protocol.h"
#include "timebase.h"
#include "imu_session.h"
#include "roll_log.h"
#include "guide_log.h"
#include "auto_record.h"
#include "avi.h"
#include "camera_perf.h"
#include "camera_exposure.h"
#include "camera_test.h"
#include "green_detector.h"
#include "green_filter.h"
#include "guide_attitude.h"
#include "guide_wire.h"
#include "vision_los.h"
#include "jpeg_enc.h"
#include "jpeg_hw.h"
#include "record_profile.h"
#include "flight_spool.h"
#include "usb_tf.h"
#include "fs_test.h"
#include "ff.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

#define DART_RECORDING_VERSION "2.6.0-green-ekf"

extern int board_clock_start(void);
extern int board_storage_start(void);
extern unsigned board_sd_ready(void);

typedef enum { WAIT_BOOT, PREPARING, ARMED, RECORDING, SAVING, DONE, ERROR_STATE,
               USB_READER, DISARMED } record_state;
static const char *const state_names[] = {
    "BOOT_WAIT", "PREPARING", "READY", "RECORDING", "SAVING", "DONE", "ERROR", "USB_READ", "DISARMED"
};
static record_state state = WAIT_BOOT;
volatile uint32_t g_boot_stage, g_fault_cfsr, g_fault_hfsr;
static uint32_t link_seq, log_seq, uart_errors, reply_overflows, imu_overflows;
static dart_parser parser;
typedef struct { uint32_t rx_us; dart_imu imu; } imu_entry;
static imu_entry imu_queue[1024] __attribute__((section(".camera_d2"), aligned(32)));
static imu_entry pre_trigger[DART_AUTO_PRE_SAMPLES] __attribute__((section(".camera_d2"), aligned(32)));
/* 320x240 Q75 实测单帧约 1.7~3.1 KB，20 KB 缓冲仍有 >6 倍余量，腾出 38 KB AXI 供飞行期 RAM 视频缓冲。 */
#define FLIGHT_JPEG_BUF_BYTES 20480u
static uint8_t jpeg_out[FLIGHT_JPEG_BUF_BYTES] __attribute__((section(".camera_buffer"), aligned(32)));
static volatile unsigned imu_head, imu_tail;
/* 辅助日志独立排队，不占 IMU 队列或命令回复队列。 */
typedef struct { uint32_t rx_us; dart_roll_log log; } roll_entry;
static roll_entry roll_queue[64];
static volatile unsigned roll_head, roll_tail, roll_drops;
static unsigned saved_roll;
static dart_imu_session imu_session;
static dart_packet replies[8];
static volatile unsigned reply_head, reply_tail;
static FATFS fs;
static FIL video, logfile, csvfile, detfile;
static unsigned video_open, log_open, csv_open, det_open, mounted, failed, camera_mode, camera_running;
static unsigned automatic, auto_fired, auto_disabled, first_imu = 1;
static unsigned pre_head, pre_count;
static dart_trigger trigger;
static uint32_t start_us, end_us, trigger_f1_us, prepare_us, session_token;
static uint32_t saved_frames, saved_imu, first_frame, last_frame, biggest, movi_bytes;
static uint32_t last_seq, imu_gaps, max_write_ms, session_imu_overflows, session_crc_errors, session_uart_errors;
static uint32_t start_camera_frames, start_camera_drops, start_camera_invalid;
static uint32_t csv_rows;
static uint32_t det_evals, det_hits, enc_fails;
/* 分阶段耗时（微秒累计）：定位板上 200ms/帧瓶颈，INFO.TXT 与 status 可见。 */
static uint32_t t_detect_us, t_annotate_us, t_encode_us, t_write_us, t_frame_us;
/* 耗时明细放DTCM的普通.bss，不占相机AXI SRAM；只在主循环访问。 */
static record_profile frame_profile;
static green_filter filter_state;
/* 600条明细72000字节，放AXI；不占DTCM栈，不在采集期间格式化CSV。 */
static green_filter_log filter_log __attribute__((section(".camera_buffer"),aligned(32)));
static uint32_t filter_export_us,filter_export_failed;
static uint32_t profile_export_us, profile_export_failed;
static char directory[16], video_path[40], log_path[40], csv_path[40], info_path[40], det_path[40], profile_path[40], filter_path[40];
#define MAX_FRAMES 600u
/* 与主机验证管线（tests/onboard_pipeline.c 默认值）一致的编码质量。 */
#define DART_JPEG_QUALITY 75
static uint32_t offsets[MAX_FRAMES], sizes[MAX_FRAMES];
static uint8_t log_buffer[8192], convert_buffer[512];
/* 自动飞行前 1.90 s 零写卡 RAM 缓冲：
 *   - IMU.DLG：D2RAM 76 KB + AXIRAM 44 KB = 120 KB（实测峰值 112.7 KB，全量零丢包）
 *   - VIDEO.AVI：AXIRAM 52 KB + DTCM 28 KB = 80 KB（从 t=0 出膛起即录 ~38 帧，含 25 fps 绿框跟踪画面，1.90 s 后刷入 AVI）
 *   - DETECT.CSV：D2RAM 5 KB（实测峰值 3.4 KB） */
typedef struct {
    uint32_t time_us;
    uint32_t size;
    uint32_t cam_frames;
} flight_vid_hdr;
static uint8_t flight_log_d2[77824] __attribute__((section(".camera_d2"), aligned(32)));
static uint8_t flight_log_axi[45056] __attribute__((section(".camera_buffer"), aligned(32)));
static uint8_t flight_vid_axi[53248] __attribute__((section(".camera_buffer"), aligned(32)));
static uint8_t flight_vid_dtcm[28672];
static uint8_t flight_det_buf[5120] __attribute__((section(".camera_d2"), aligned(32)));
static dart_spool log_spool, video_spool, det_spool;
static unsigned log_spool_draining, quiet_sd_flushes, quiet_det_drops;
static unsigned quiet_vid_pre_cnt, quiet_vid_vis_cnt, quiet_vid_saved, quiet_vid_drops;
static uint32_t sync_sent, sync_ready_time, sync_f1_time;
static volatile unsigned sync_ready;
static unsigned sync_pending;
static volatile uint32_t last_imu_rx;
static uint32_t last_good_frame, last_led_sent;
/* 导引状态：偏航默认方案 A 过载 PN + 1 kHz 姿态历史缓存，俯仰保留比例追踪。 */
static guide_state guide;
static guide_attitude guide_att;
static volatile int16_t latest_gyro[3], latest_accel[3];
static uint32_t last_guide_us;
static unsigned guide_time_primed;
static unsigned saved_guide_logs;

void _init(void) {} void _fini(void) {}
void SysTick_Handler(void) { HAL_IncTick(); }
uint32_t board_micros(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint32_t ms = HAL_GetTick(), cycles = SysTick->VAL, load = SysTick->LOAD;
    if (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) { ms++; cycles = SysTick->VAL; }
    __set_PRIMASK(irq);
    return dart_systick_micros(ms, load, cycles);
}

static int wire_send(uint8_t type, const void *data, unsigned n)
{
    uint8_t wire[DART_WIRE_MAX];
    size_t length = dart_encode(type, link_seq++, data, n, wire);
    if (!length) return -1;
    for (size_t i = 0; i < length; i++) {
        uint32_t begin = board_micros();
        while (!(USART3->ISR & USART_ISR_TXE_TXFNF))
            if ((uint32_t)(board_micros() - begin) > 2000) { uart_errors++; return -1; }
        USART3->TDR = wire[i];
    }
    return 0;
}

static void reply(const char *fmt, ...)
{
    char text[DART_PAYLOAD_MAX + 1]; va_list args;
    va_start(args, fmt); vsnprintf(text, sizeof(text), fmt, args); va_end(args);
    wire_send(DART_REPLY, text, (unsigned)strlen(text));
}
void bench_puts(const char *s)
{
    char line[DART_PAYLOAD_MAX + 1]; unsigned n = 0;
    while (*s) {
        if (*s == '\r') { s++; continue; }
        if (*s == '\n') { if (n) { wire_send(DART_REPLY, line, n); n = 0; } s++; continue; }
        line[n++] = *s++;
        if (n == DART_PAYLOAD_MAX) { wire_send(DART_REPLY, line, n); n = 0; }
    }
    if (n) wire_send(DART_REPLY, line, n);
}
void HardFault_Handler(void)
{
    g_fault_cfsr = SCB->CFSR; g_fault_hfsr = SCB->HFSR;
    reply("H750 HARDFAULT stage=%lu cfsr=%08lX hfsr=%08lX",
          (unsigned long)g_boot_stage, (unsigned long)g_fault_cfsr, (unsigned long)g_fault_hfsr);
    for (;;) {}
}
static void uart_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_USART3_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_10 | GPIO_PIN_11; gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP; gpio.Speed = GPIO_SPEED_FREQ_HIGH; gpio.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &gpio);
    USART3->CR1 = 0; USART3->CR2 = 0; USART3->CR3 = 0; USART3->PRESC = 0;
    USART3->BRR = (HAL_RCC_GetPCLK1Freq() + 460800) / 921600; USART3->ICR = 0xFFFFFFFF;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE;
    /* 串口优先于相机帧结束中断，避免等待 DMA 排空时丢字节。 */
    HAL_NVIC_SetPriority(USART3_IRQn, 1, 0); HAL_NVIC_EnableIRQ(USART3_IRQn);
}
void USART3_IRQHandler(void)
{
    uint32_t flags = USART3->ISR;
    if (flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        uart_errors++; USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }
    if (!(flags & USART_ISR_RXNE_RXFNE)) return;
    dart_packet p;
    if (dart_parse(&parser, (uint8_t)USART3->RDR, &p) != 1) return;
    if (p.type == DART_IMU) {
        /* F103正常模式持续发送；窗口外直接丢弃，不挤占命令回复队列。 */
        if (!dart_imu_session_accepts(&imu_session, &p)) return;
        unsigned next = (imu_head + 1) & 1023;
        if (next == imu_tail) { imu_overflows++; return; }
        last_imu_rx = board_micros(); imu_queue[imu_head].rx_us = last_imu_rx;
        memcpy(&imu_queue[imu_head].imu, p.data, sizeof(dart_imu)); __DMB(); imu_head = next;
        /* 日志保留坏样本，导引快照只更新有效读数。 */
        dart_imu sample; memcpy(&sample, p.data, sizeof(sample));
        if (dart_imu_control_valid(&sample)) {
            for (unsigned k = 0; k < 3; k++) { latest_gyro[k] = sample.gyro[k]; latest_accel[k] = sample.accel[k]; }
        }
    } else if (p.type == DART_ROLL_LOG) {
        if (!imu_session.accepting) return;
        unsigned next = (roll_head+1) % 64;
        if (next==roll_tail || !dart_roll_log_packet(&p)) { roll_drops++; return; }
        roll_queue[roll_head].rx_us = board_micros();
        memcpy(&roll_queue[roll_head].log, p.data, sizeof(dart_roll_log));
        __DMB(); roll_head = next;
    } else if (p.type == DART_SYNC && p.length == 8) {
        if (dart_get32(p.data) == sync_sent) {
            sync_ready_time = board_micros(); sync_f1_time = dart_get32(p.data + 4); sync_ready = 1;
        }
    } else {
        dart_imu_session_reply(&imu_session, &p);
        unsigned next = (reply_head + 1) & 7;
        if (next == reply_tail) { reply_overflows++; return; }
        replies[reply_head] = p; __DMB(); reply_head = next;
    }
}

static void send_led(void)
{
    unsigned led = state == ARMED ? DART_LED_ARMED : state == RECORDING ? DART_LED_RECORDING :
                   state == SAVING ? DART_LED_SAVING : state == DONE ? DART_LED_DONE :
                   state == ERROR_STATE ? DART_LED_ERROR : state == USB_READER ? DART_LED_USB :
                   DART_LED_PREPARE;
    char text[16]; snprintf(text, sizeof(text), "LED %u", led);
    wire_send(DART_COMMAND, text, (unsigned)strlen(text)); last_led_sent = HAL_GetTick();
    /* 旧 F103 忽略订阅。重复请求不重置采样时钟或控制器。 */
    if (automatic && (state == ARMED || state == RECORDING))
        wire_send(DART_ROLL_LOG, NULL, 0);
}
/* 长流程（保存、挂载、导出）里穿插发心跳，避免 F103 因 3.5s 无消息误报红灯。
 * 最多 500ms 发一次，单次约 0.15ms，不碰 SD、不分配内存。 */
static void keepalive(void)
{
    if (HAL_GetTick() - last_led_sent >= 500) send_led();
}
static FRESULT write_exact(FIL *file, const void *data, UINT count)
{
    keepalive();                       /* 所有文件写入前顺带发心跳 */
    UINT written = 0; uint32_t begin = HAL_GetTick();
    FRESULT result = f_write(file, data, count, &written);
    uint32_t elapsed = HAL_GetTick() - begin;
    if (elapsed > max_write_ms) max_write_ms = elapsed;
    return result == FR_OK && written != count ? FR_DISK_ERR : result;
}
static int flight_quiet_now(uint32_t now_us)
{
    return guide_sd_quiet_active(automatic, auto_fired, state == RECORDING, now_us, start_us);
}
static int flush_log_chunk(uint32_t max_bytes)
{
    const uint8_t *ptr = NULL;
    uint32_t n = dart_spool_peek(&log_spool, &ptr, max_bytes);
    if (!n) return 0;
    if (write_exact(&logfile, ptr, (UINT)n) != FR_OK) { failed = 1; return -1; }
    dart_spool_consume(&log_spool, n);
    return 0;
}
static int flush_log(void)
{
    while (dart_spool_used(&log_spool) > 0u) {
        if (flush_log_chunk(8192u)) return -1;
    }
    return 0;
}
static int flush_det_spool(void)
{
    while (dart_spool_used(&det_spool) > 0u) {
        const uint8_t *ptr = NULL;
        uint32_t n = dart_spool_peek(&det_spool, &ptr, 4096u);
        if (!n) break;
        if (write_exact(&detfile, ptr, (UINT)n) != FR_OK) { failed = 1; return -1; }
        dart_spool_consume(&det_spool, n);
    }
    return 0;
}
static int log_packet(uint8_t kind, uint32_t time, const void *data, unsigned n)
{
    uint8_t payload[DART_PAYLOAD_MAX], wire[DART_WIRE_MAX];
    if (n + 4 > sizeof(payload)) return -1;
    dart_put32(payload, time); if (n) memcpy(payload + 4, data, n);
    unsigned count = (unsigned)dart_encode(kind, log_seq++, payload, n + 4, wire);
    if (dart_spool_free(&log_spool) < count) {
        if (flight_quiet_now(board_micros())) quiet_sd_flushes++;
        if (flush_log_chunk(8192u)) return -1;
    }
    if (!dart_spool_push(&log_spool, wire, count)) { failed = 1; return -1; }
    return 0;
}
static void log_event(const char *text) { if (log_open) log_packet(19, board_micros(), text, (unsigned)strlen(text)); }
static void save_imu(const imu_entry *entry)
{
    if (first_imu) first_imu = 0;
    else if (entry->imu.sequence != last_seq + 1) imu_gaps += entry->imu.sequence - last_seq - 1;
    last_seq = entry->imu.sequence;
    if (!log_packet(16, entry->rx_us, &entry->imu, sizeof(entry->imu))) saved_imu++;
}
static void sync_request(void)
{
    uint8_t time[4]; sync_sent = board_micros(); dart_put32(time, sync_sent); sync_ready = 0;
    wire_send(DART_SYNC, time, 4); sync_pending = 1;
}

static void begin_recording(const imu_entry *entry)
{
    /* 以确认超过阈值的那个样本为零时刻，不把准备文件的时间计入10秒。 */
    start_us = entry->rx_us; end_us = start_us + DART_AUTO_DURATION_US;
    guide_reset(&guide); last_guide_us = start_us; guide_time_primed = 0;
    guide_att_start(&guide_att, &entry->imu, entry->rx_us);
    trigger_f1_us = entry->imu.time_us; state = RECORDING;
    if (automatic) { auto_fired = 1; log_spool_draining = 1; }
    start_camera_frames = camera_frames; start_camera_drops = camera_drops; start_camera_invalid = camera_invalid;
    char text[76];
    snprintf(text, sizeof(text), "TRIGGER f1_us=%lu h7_us=%lu auto=%u norm_mg=%lu",
             (unsigned long)trigger_f1_us, (unsigned long)start_us, automatic,
             (unsigned long)dart_accel_norm_mg(entry->imu.accel));
    log_event(text);
    unsigned oldest = (pre_head + DART_AUTO_PRE_SAMPLES - pre_count) % DART_AUTO_PRE_SAMPLES;
    for (unsigned i = 0; i < pre_count && !failed; i++) save_imu(&pre_trigger[(oldest + i) % DART_AUTO_PRE_SAMPLES]);
    pre_count = 0;
    reply("SESSION START id=%06lX duration=10 auto=%u", (unsigned long)session_token, automatic);
    send_led();
}
static void drain_imu(void)
{
    while (imu_tail != imu_head) {
        imu_entry entry = imu_queue[imu_tail]; __DMB(); imu_tail = (imu_tail + 1) & 1023;
        if (state == RECORDING || state == SAVING) {
            /* STOP 的往返期间还可能收到数据，只保存截止时刻以前的样本。 */
            if ((int32_t)(entry.rx_us - end_us) < 0) {
                save_imu(&entry);
                if (state == RECORDING) guide_att_step(&guide_att, &entry.imu, entry.rx_us);
            }
        } else if (state == PREPARING || state == ARMED) {
            guide_att_calibrate(&guide_att, &entry.imu);
            pre_trigger[pre_head] = entry; pre_head = (pre_head + 1) % DART_AUTO_PRE_SAMPLES;
            if (pre_count < DART_AUTO_PRE_SAMPLES) pre_count++;
            if (state == ARMED && dart_record_trigger(&trigger, &entry.imu)) begin_recording(&entry);
        }
    }
    /* 首个触发样本可能仍在上述 IMU 队列中，进入录像后再写 PWM 快照。 */
    while ((state == RECORDING || state == SAVING) && roll_tail != roll_head) {
        roll_entry entry = roll_queue[roll_tail]; __DMB(); roll_tail = (roll_tail+1) % 64;
        if ((int32_t)(entry.rx_us-end_us) < 0 &&
            !log_packet(DART_LOG_ROLL, entry.rx_us, &entry.log, sizeof(entry.log)))
            saved_roll++;
    }
}
static void save_frame_ex(const uint8_t *bytes, uint32_t n, uint32_t time, uint32_t cam_cnt)
{
    if ((int32_t)(time - start_us) < 0 || (int32_t)(time - end_us) >= 0) return;
    if (saved_frames >= MAX_FRAMES) { failed = 1; return; }
    uint8_t chunk[8]; memcpy(chunk, "00dc", 4); dart_put32(chunk + 4, n);
    offsets[saved_frames] = 4 + movi_bytes; sizes[saved_frames] = n;
    if (write_exact(&video, chunk, 8) != FR_OK || write_exact(&video, bytes, n) != FR_OK) { failed = 1; return; }
    if (n & 1) { uint8_t zero = 0; if (write_exact(&video, &zero, 1) != FR_OK) { failed = 1; return; } }
    if (!saved_frames) first_frame = time;
    last_frame = time; if (n > biggest) biggest = n;
    uint8_t info[12]; dart_put32(info, saved_frames); dart_put32(info + 4, n); dart_put32(info + 8, cam_cnt);
    log_packet(17, time, info, 12); saved_frames++; movi_bytes += 8 + n + (n & 1);
}
static void save_frame(const uint8_t *bytes, uint32_t n, uint32_t time)
{
    save_frame_ex(bytes, n, time, camera_frames);
}
static int flush_video_spool_one(void)
{
    if (!video_open || dart_spool_used(&video_spool) < sizeof(flight_vid_hdr)) return 0;
    flight_vid_hdr hdr;
    if (!dart_spool_pop(&video_spool, &hdr, (uint32_t)sizeof(hdr))) return 0;
    if (hdr.size > sizeof(jpeg_out) || !dart_spool_pop(&video_spool, jpeg_out, hdr.size)) {
        dart_spool_reset(&video_spool);
        return -1;
    }
    save_frame_ex(jpeg_out, hdr.size, hdr.time_us, hdr.cam_frames);
    return failed ? -1 : 0;
}
static int flush_video_spool_all(void)
{
    while (video_open && dart_spool_used(&video_spool) >= sizeof(flight_vid_hdr) && !failed) {
        if (flush_video_spool_one()) return -1;
    }
    return 0;
}
/* 相机倒装：整帧旋转 180°（原地、O(1) 临时变量），使后续检测坐标、
 * 标注和存盘的视频都处于"正置"方向。
 * YUV422 一个像素对占 4 字节 [Y0,Cb,Y1,Cr]；整体反转像素对顺序后再
 * 交换每对内部的 Y0/Y1，即完成 180° 旋转，色度仍与同对两像素对应。 */
static void frame_rotate180(uint8_t *frame)
{
    uint32_t *p = (uint32_t *)frame;
    const unsigned pairs = (unsigned)(DART_DET_WIDTH * DART_DET_HEIGHT / 2);
    for (unsigned k = 0; k < pairs / 2; k++) {
        uint32_t t = p[k]; p[k] = p[pairs - 1 - k]; p[pairs - 1 - k] = t;
    }
    for (unsigned k = 0; k < pairs; k++) {
        uint32_t v = p[k];
        p[k] = (v & 0xFF00FF00u) | ((v & 0xFFu) << 16) | ((v >> 16) & 0xFFu);
    }
}

/* 仅在本次自动触发的录像窗口内下发导引。
 * frame_us 为 DCMI 帧完成时刻；姿态按 (frame_us - GUIDE_CAM_EXP_LEAD_US) 反查历史缓存。
 * 返回 1 表示填充了本帧导引日志，待编码保存阶段写入 IMU.DLG（避免写卡延迟阻塞串口发包）。 */
static int guide_tick(const dart_detection *det, uint32_t frame_us, dart_guide_log *log_out)
{
    float yaw = 0.0f, pitch = 0.0f;
    if (det->found) {
        dart_los_deg((float)det->center_x_q16 / 65536.0f,
                     (float)det->center_y_q16 / 65536.0f, &yaw, &pitch);
    }
    int16_t gy, gz, ax;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    gy = latest_gyro[1]; gz = latest_gyro[2]; ax = latest_accel[0];
    __set_PRIMASK(irq);
    guide.found = det->found ? 1 : 0;
    guide.yaw_deg = yaw;
    guide.pitch_deg = pitch;
    guide.area_px2 = (float)det->area_q8 / 256.0f;
    guide.gyro_y_dps = (float)gy * (2000.0f / 32768.0f);
    guide.gyro_z_dps = (float)gz * (2000.0f / 32768.0f);
    guide.acc_x_mps2 = (float)ax * (9.80665f * 24.0f / 32768.0f);
    if (guide_time_primed && (int32_t)(frame_us - last_guide_us) <= 0) return 0;
    guide.dt_us = guide_time_primed ? frame_us - last_guide_us : 20000u;
    last_guide_us = frame_us;
    guide_time_primed = 1;
    int32_t since = (int32_t)(frame_us - start_us);
    guide.since_trigger_us = since > 0 ? (uint32_t)since : 0u;

    /* 按曝光中心对齐时刻反查 1 kHz 历史姿态，并投影 10° 下倾相机视线到水平面。 */
    float q_cap[4];
    uint32_t align_us = frame_us - GUIDE_CAM_EXP_LEAD_US;
    int att_ok = guide_att_lookup(&guide_att, align_us, q_cap);
    float head_deg = 0.0f, los_deg = 0.0f, el_deg = 0.0f;
    if (att_ok) {
        guide_att_project_los_3d_deg(&guide_att, q_cap, yaw, pitch, GUIDE_CAM_TILT_DEG,
                                     &head_deg, &los_deg, &el_deg);
    }
    guide.los_inertial_valid = att_ok;
    guide.head_right_deg = head_deg;
    guide.los_horiz_deg = los_deg;
    guide.los_el_deg = el_deg;

    if (guide_step(&guide)) guide_send(&guide, wire_send);

    if (log_out) {
        uint8_t flags = 0;
        if (guide.found) flags |= GUIDE_LOG_FOUND;
        if (guide.active) flags |= GUIDE_LOG_ACTIVE;
        if (guide.release) flags |= GUIDE_LOG_RELEASE;
        if (guide.use_pn) flags |= GUIDE_LOG_PN_MODE;
        if (guide.pn_frozen) flags |= GUIDE_LOG_FROZEN;
        if (guide.pn_rejected) flags |= GUIDE_LOG_REJECTED;
        if (att_ok) flags |= GUIDE_LOG_ATT_VALID;
        uint32_t dt10 = guide.dt_us / 10u;
        *log_out = (dart_guide_log){
            .capture_us = guide.since_trigger_us,
            .head_mdeg = (int32_t)lroundf(guide.head_right_deg * 1000.0f),
            .lam_meas_mdeg = (int32_t)lroundf(guide.lam_meas_deg * 1000.0f),
            .lam_hat_mdeg = (int32_t)lroundf(guide.lam_hat_deg * 1000.0f),
            .lam_dot_mdeg_s = (int32_t)lroundf(guide.lam_dot_hat_dps * 1000.0f),
            .ay_cmd_mmps2 = guide.ay_cmd_mmps2,
            .pitch_w10 = guide.w10[0],
            .yaw_w10 = guide.w10[1],
            .dt_us_10 = (uint16_t)(dt10 > 65535u ? 65535u : dt10),
            .ab_state = guide.ab_state,
            .flags = flags,
            .version = DART_GUIDE_LOG_VERSION,
            .reserved = 0,
        };
        return 1;
    }
    return 0;
}

/* 板内管线：检测 -> EKF估计/RAM明细 -> 原始检测标注 -> JPEG -> AVI/DETECT。
 * bytes 指向相机 slot 里的 YUV422 帧（slot 已被 camera_take 持有，DMA 不会再写）；
 * 外接矩形与坐标文本直接画在该缓冲内，随后整帧编码成 Baseline JPEG。
 * 标注在检测之后进行，因此绘图不会影响检测（阈值判定只看原始帧）。 */
static void process_frame(const uint8_t *bytes, uint32_t time)
{
    if ((int32_t)(time - start_us) < 0 || (int32_t)(time - end_us) >= 0) return;
    int quiet = flight_quiet_now(time);
    if (!quiet && saved_frames >= MAX_FRAMES) { failed = 1; return; }
    uint32_t capture_us = time - start_us;
    int vision_active = capture_us >= guide_vision_start_us(automatic);
    /* 静默期视频抽帧策略（t=0 出膛即录，全程存 80 KB RAM，零 SD 阻塞）：
     *   - 0~0.70 s（视觉前）：每 3 帧存 1 帧（~16.7 fps，约 12 帧），出膛第一帧即入镜；
     *   - 0.70~1.90 s（制导期）：先 50 Hz 检测+下发导引，仅当本帧检测 < 9 ms（ROI 锁定约 0.8 ms）
     *     且为偶数帧（~25 fps，约 27 帧）时画绿框并硬件编码进 RAM，总耗时 ~7.3 ms << 20 ms 绝不丢 50 Hz。 */
    int quiet_want_pre_vid = (quiet && !vision_active && ((quiet_vid_pre_cnt++ % 3u) == 0u) &&
                              dart_spool_free(&video_spool) >= 4096u);
    if (!quiet || vision_active || quiet_want_pre_vid) {
        if (DART_VIDEO_ROTATE_180) frame_rotate180((uint8_t *)bytes);
    }
    uint32_t t0 = board_micros(), t2, t3, t4;
    record_profile_row timing = {0};
    green_filter_row filter_row={0};
    filter_row.time_us=capture_us;filter_row.avi_index=UINT32_MAX;filter_row.estimate.nis=-1;
    timing.capture_us = capture_us;
    timing.queue_us = t0 - time;
    timing.avi_index = UINT32_MAX;
    timing.result = PROFILE_PROCESS_ERROR;
    unsigned frame_index = saved_frames;
    dart_detection det = {0};
    dart_guide_log guide_log = {0};
    int have_guide_log = 0;
    int result;
    if (!vision_active) {
        /* 早帧即使排队到门限之后才处理，也只录像（静默期仅记时序不碰 SD/JPEG）。
         * 不改 ROI、最近命中、导引时基或任何视觉滤波状态，首个有效时段的帧自然从全图开始。 */
        det.source = DET_SKIPPED;
        timing.detection.search_mode = DET_SEARCH_SKIPPED;
        filter_row.estimate.status = GF_SKIPPED;
        t2 = board_micros();
    } else {
        det_evals++;
        result = green_detect_profiled(bytes, &det, &timing.detection, board_micros);
        uint32_t t1 = board_micros();
        timing.stage_us[0] = t1 - t0;
        if (result) { failed = 1; t4 = t1; goto profile_complete; }
        /* 导引先于记录 EKF、JPEG 和写卡；手动录像和收尾排队帧不得下发。 */
        if (guide_session_enabled(automatic, auto_fired, state == RECORDING))
            have_guide_log = guide_tick(&det, time, &guide_log);
        filter_row.measured[0] = (float)det.center_x_q16 / 65536.0f;
        filter_row.measured[1] = (float)det.center_y_q16 / 65536.0f;
        filter_row.measured[2] = (float)det.area_q8 / 256.0f;
        green_filter_step(&filter_state, time, det.found, filter_row.measured[0],
                          filter_row.measured[1], filter_row.measured[2], &filter_row.estimate);
        uint32_t tf = board_micros();
        timing.filter_us = filter_row.elapsed_us = tf - t1;
        if (det.found) det_hits++;
        int quiet_want_vis_vid = (quiet && timing.stage_us[0] < 9000u &&
                                  ((quiet_vid_vis_cnt++ % 2u) == 0u) &&
                                  dart_spool_free(&video_spool) >= 4096u);
        if (!quiet || quiet_want_vis_vid) {
            green_annotate((uint8_t *)bytes, &det,
                           (int)(quiet ? quiet_vid_saved : saved_frames),
                           (int32_t)((timing.capture_us / 1000u) * 256u));
        }
        t2 = board_micros();
        timing.stage_us[1] = t2 - tf;
        if (quiet_want_vis_vid) quiet_want_pre_vid = 1;
    }
    if (quiet) {
        /* 飞行静默写卡窗（0~1.90 s）：零 SD 写盘，选中帧硬件编码入 80 KB RAM 缓冲，1.90 s 后顺序写入 VIDEO.AVI。 */
        if (quiet_want_pre_vid) {
            uint32_t jpeg_size = sizeof(jpeg_out);
            result = jpeg_encode_yuv422(bytes, DART_JPEG_QUALITY, jpeg_out, &jpeg_size);
            t3 = board_micros();
            timing.stage_us[2] = t3 - t2;
            if (!result && jpeg_size > 0u) {
                flight_vid_hdr hdr = { .time_us = time, .size = jpeg_size, .cam_frames = camera_frames };
                if (dart_spool_free(&video_spool) >= (uint32_t)sizeof(hdr) + jpeg_size) {
                    dart_spool_push(&video_spool, &hdr, (uint32_t)sizeof(hdr));
                    dart_spool_push(&video_spool, jpeg_out, jpeg_size);
                    quiet_vid_saved++;
                } else {
                    quiet_vid_drops++;
                }
            } else if (result) {
                enc_fails++;
            }
        } else {
            t3 = t2;
        }
        if (have_guide_log && log_open &&
            !log_packet(DART_LOG_GUIDE, time, &guide_log, sizeof(guide_log))) {
            saved_guide_logs++;
        }
        if (det_open && vision_active) {
            char line[128], ys[16] = "", ps[16] = "";
            int32_t cx = det.found ? det.center_x_q16 : 0, cy = det.found ? det.center_y_q16 : 0;
            if (det.found) {
                float yaw = 0.0f, pitch = 0.0f;
                dart_los_deg((float)cx / 65536.0f, (float)cy / 65536.0f, &yaw, &pitch);
                int yaw10 = (int)(yaw >= 0.0f ? yaw * 10.0f + 0.5f : yaw * 10.0f - 0.5f);
                int pitch10 = (int)(pitch >= 0.0f ? pitch * 10.0f + 0.5f : pitch * 10.0f - 0.5f);
                snprintf(ys, sizeof(ys), "%s%d.%d", yaw10 < 0 ? "-" : "",
                         (yaw10 < 0 ? -yaw10 : yaw10) / 10, (yaw10 < 0 ? -yaw10 : yaw10) % 10);
                snprintf(ps, sizeof(ps), "%s%d.%d", pitch10 < 0 ? "-" : "",
                         (pitch10 < 0 ? -pitch10 : pitch10) / 10, (pitch10 < 0 ? -pitch10 : pitch10) % 10);
            }
            unsigned area = (unsigned)det.area_q8 >> 8;
            int n = snprintf(line, sizeof(line), "%u,%ld,%u,%ld.%02lu,%ld.%02lu,%d,%s,%s,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
                             frame_index, (long)(time - start_us), det.found ? 1u : 0u,
                             (long)(cx >> 16), (unsigned long)(((uint32_t)cx & 0xFFFFu) * 100u >> 16),
                             (long)(cy >> 16), (unsigned long)(((uint32_t)cy & 0xFFFFu) * 100u >> 16),
                             det.found ? det.radius : 0, ys, ps,
                             (unsigned)det.source, (unsigned)det.jump_blocked,
                             (unsigned)det.peak_r, (unsigned)det.peak_g, (unsigned)det.peak_b,
                             (unsigned)det.green_area_px, area - det.green_area_px, area);
            if (n > 0 && (unsigned)n < sizeof(line)) {
                if (!dart_spool_push(&det_spool, line, (uint32_t)n)) quiet_det_drops++;
            }
        }
        t4 = board_micros();
        timing.stage_us[3] = t4 - t3;
        timing.result = failed ? PROFILE_WRITE_ERROR : PROFILE_OK;
        goto profile_complete;
    }
    /* 静默期视频尚在后台排空写入 AVI 时，暂缓落地后实时视频帧写入，保证 VIDEO.AVI 严格时间递增。 */
    if (dart_spool_used(&video_spool) > 0u) {
        t3 = t2;
        if (have_guide_log && log_open &&
            !log_packet(DART_LOG_GUIDE, time, &guide_log, sizeof(guide_log))) {
            saved_guide_logs++;
        }
        t4 = board_micros();
        timing.stage_us[3] = t4 - t3;
        timing.result = failed ? PROFILE_WRITE_ERROR : PROFILE_OK;
        goto profile_complete;
    }
    uint32_t jpeg_size = sizeof(jpeg_out);
    result = jpeg_encode_yuv422(bytes, DART_JPEG_QUALITY, jpeg_out, &jpeg_size);
    t3 = board_micros();
    timing.stage_us[2] = t3 - t2;
    if (result) { enc_fails++; timing.result = PROFILE_ENCODE_ERROR; t4 = t3; goto profile_complete; }
    save_frame(jpeg_out, jpeg_size, time);
    if (have_guide_log && log_open &&
        !log_packet(DART_LOG_GUIDE, time, &guide_log, sizeof(guide_log))) {
        saved_guide_logs++;
    }
    if (det_open) {
        if (dart_spool_used(&det_spool) > 0u) flush_det_spool();
        char line[128], ys[16] = "", ps[16] = "";
        int32_t cx = det.found ? det.center_x_q16 : 0, cy = det.found ? det.center_y_q16 : 0;
        if (det.found) {
            /* 像素→视线角；DART_VISION_ROLL_180 在此处统一修正倒置安装。
             * 未检出时两列留空，避免 0.0 被误读成"目标在正前方"。 */
            float yaw = 0.0f, pitch = 0.0f;
            dart_los_deg((float)cx / 65536.0f, (float)cy / 65536.0f, &yaw, &pitch);
            int yaw10 = (int)(yaw >= 0.0f ? yaw * 10.0f + 0.5f : yaw * 10.0f - 0.5f);
            int pitch10 = (int)(pitch >= 0.0f ? pitch * 10.0f + 0.5f : pitch * 10.0f - 0.5f);
            snprintf(ys, sizeof(ys), "%s%d.%d", yaw10 < 0 ? "-" : "",
                     (yaw10 < 0 ? -yaw10 : yaw10) / 10, (yaw10 < 0 ? -yaw10 : yaw10) % 10);
            snprintf(ps, sizeof(ps), "%s%d.%d", pitch10 < 0 ? "-" : "",
                     (pitch10 < 0 ? -pitch10 : pitch10) / 10, (pitch10 < 0 ? -pitch10 : pitch10) % 10);
        }
        /* 保留原八列。小点被跳变检查拒绝时，只记颜色证据，不冒充一次检出。 */
        unsigned area = (unsigned)det.area_q8 >> 8;
        int n = snprintf(line, sizeof(line), "%u,%ld,%u,%ld.%02lu,%ld.%02lu,%d,%s,%s,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
                         frame_index, (long)(time - start_us), det.found ? 1u : 0u,
                         (long)(cx >> 16), (unsigned long)(((uint32_t)cx & 0xFFFFu) * 100u >> 16),
                         (long)(cy >> 16), (unsigned long)(((uint32_t)cy & 0xFFFFu) * 100u >> 16),
                         det.found ? det.radius : 0, ys, ps,
                         (unsigned)det.source, (unsigned)det.jump_blocked,
                         (unsigned)det.peak_r, (unsigned)det.peak_g, (unsigned)det.peak_b,
                         (unsigned)det.green_area_px, area - det.green_area_px, area);
        if (n < 0 || (unsigned)n >= sizeof(line) || write_exact(&detfile, line, (UINT)n) != FR_OK) failed = 1;
    }
    t4 = board_micros();
    timing.stage_us[3] = t4 - t3;
    timing.result = failed || saved_frames != frame_index + 1 ? PROFILE_WRITE_ERROR : PROFILE_OK;
    if (saved_frames == frame_index + 1) timing.avi_index = frame_index;
profile_complete:
    /* 错误帧也计时；采集期间不新增printf/f_write/串口输出。 */
    timing.total_us = t4 - t0;
    timing.camera_drops = camera_drops - start_camera_drops;
    t_detect_us += timing.stage_us[0]; t_annotate_us += timing.stage_us[1];
    t_encode_us += timing.stage_us[2]; t_write_us += timing.stage_us[3];
    t_frame_us += timing.total_us;
    uint32_t cycle_start = DWT->CYCCNT;
    uint32_t slot = record_profile_append(&frame_profile, &timing);
    filter_row.avi_index=timing.avi_index;
    green_filter_log_append(&filter_log,&filter_row);
    record_profile_note_cycles(&frame_profile, slot, DWT->CYCCNT - cycle_start);
}
static void stop_stream(void)
{
    /* 先关闭本地窗口，F103正常模式的PWM/IMU继续运行。
     * 调试模式和旧版F103仍回复STOPPED；新版正常模式回复CONTINUOUS。 */
    dart_imu_session_end(&imu_session);
    wire_send(DART_COMMAND, "IMU STOP", 8);
    uint32_t begin = board_micros();
    while (!imu_session.released && (uint32_t)(board_micros() - begin) < 30000) {}
}
static void release_card(void)
{
    if (mounted) { f_mount(NULL, "0:", 0); mounted = 0; }
    fs_disk_write_enabled = 0; usb_tf_set_busy(0);
}
static void cancel_preparation(void)
{
    /* 仅删除本次尚未触发、由本程序新建的空会话，不碰任何已有采集文件。 */
    stop_stream();
    if (camera_running) { camera_stop(); camera_running = 0; }
    keepalive();
    if (video_open) { if (!fs_disk_is_offline()) { f_close(&video); f_unlink(video_path); } video_open = 0; }
    keepalive();
    if (log_open) { if (!fs_disk_is_offline()) { f_close(&logfile); f_unlink(log_path); } log_open = 0; }
    keepalive();
    if (csv_open) { if (!fs_disk_is_offline()) { f_close(&csvfile); f_unlink(csv_path); } csv_open = 0; }
    keepalive();
    if (det_open) { if (!fs_disk_is_offline()) { f_close(&detfile); f_unlink(det_path); } det_open = 0; }
    keepalive();
    if (directory[0] && !fs_disk_is_offline()) f_unlink(directory);
    release_card(); pre_count = 0;
}

static int export_csv(void)
{
    /* 高速采集结束后才转换CSV；避免每毫秒格式化文本影响采样和录像。 */
    if (fs_disk_is_offline()) return -1;
    keepalive();
    FIL input; dart_parser decode = {0}; dart_packet packet;
    if (f_open(&input, log_path, FA_READ) != FR_OK) return -1;
    unsigned used = 0; int error = 0; UINT count;
    for (;;) {
        keepalive();
        if (fs_disk_is_offline() || f_read(&input, convert_buffer, sizeof(convert_buffer), &count) != FR_OK) { error = 1; break; }
        if (!count) break;
        for (unsigned i = 0; i < count; i++) {
            if (dart_parse(&decode, convert_buffer[i], &packet) != 1) continue;
            if (packet.type != 16 || packet.length != 4 + sizeof(dart_imu)) continue;
            dart_imu sample; memcpy(&sample, packet.data + 4, sizeof(sample));
            char line[256]; int n = dart_imu_csv_line(line, sizeof(line), &sample, trigger_f1_us);
            if (n < 0 || (unsigned)n >= sizeof(line)) { error = 1; break; }
            if (used + (unsigned)n > sizeof(log_buffer)) {
                if (write_exact(&csvfile, log_buffer, used) != FR_OK) { error = 1; break; }
                used = 0;
            }
            memcpy(log_buffer + used, line, (unsigned)n); used += (unsigned)n; csv_rows++;
        }
        if (error) break;
        keepalive();
    }
    if (!error && used && write_exact(&csvfile, log_buffer, used) != FR_OK) error = 1;
    keepalive();
    if (f_close(&input) != FR_OK || decode.errors || decode.count || csv_rows != saved_imu) error = 1;
    return error ? -1 : 0;
}
static int export_filter(void)
{
    if (fs_disk_is_offline()) return -1;
    keepalive();
    FIL output;
    if(f_open(&output,filter_path,FA_WRITE|FA_CREATE_NEW)!=FR_OK)return -1;
    int error=write_exact(&output,green_filter_csv_header,(UINT)strlen(green_filter_csv_header))!=FR_OK;
    unsigned used=0;
    for(uint32_t i=0;i<filter_log.stored && !error;++i) {
        if (fs_disk_is_offline()) { error = 1; break; }
        char line[GREEN_FILTER_CSV_LINE_CAPACITY];
        int n=green_filter_csv_line(line,sizeof(line),i+1,&filter_log.rows[i]);
        if(n<0 || (unsigned)n>=sizeof(line)){error=1;break;}
        if(used+(unsigned)n>sizeof(log_buffer)) {
            if(write_exact(&output,log_buffer,used)!=FR_OK){error=1;break;}
            used=0;
        }
        memcpy(log_buffer+used,line,(unsigned)n);used+=(unsigned)n;
        keepalive();
    }
    if(!error && used && write_exact(&output,log_buffer,used)!=FR_OK)error=1;
    keepalive();
    if(f_close(&output)!=FR_OK)error=1;
    return error ? -1 : 0;
}
static int export_profile(void)
{
    /* 相机、IMU及原始文件均已停止/关闭；复用日志缓冲，不在采集期写耗时CSV。 */
    if (fs_disk_is_offline()) return -1;
    keepalive();
    FIL output;
    if (f_open(&output, profile_path, FA_WRITE | FA_CREATE_NEW) != FR_OK) return -1;
    int error = write_exact(&output, record_profile_csv_header,
                            (UINT)strlen(record_profile_csv_header)) != FR_OK;
    unsigned used = 0;
    for (uint32_t i = 0; i < frame_profile.stored && !error; ++i) {
        if (fs_disk_is_offline()) { error = 1; break; }
        char line[RECORD_PROFILE_CSV_LINE_CAPACITY];
        int n = record_profile_csv_line(line, sizeof(line), i + 1, &frame_profile.rows[i]);
        if (n < 0 || (unsigned)n >= sizeof(line)) { error = 1; break; }
        if (used + (unsigned)n > sizeof(log_buffer)) {
            if (write_exact(&output, log_buffer, used) != FR_OK) { error = 1; break; }
            used = 0;
        }
        memcpy(log_buffer + used, line, (unsigned)n); used += (unsigned)n;
        keepalive();
    }
    if (!error && used && write_exact(&output, log_buffer, used) != FR_OK) error = 1;
    keepalive();
    if (f_close(&output) != FR_OK) error = 1;
    return error ? -1 : 0;
}
static void write_profile_info(FIL *info)
{
    if (!camera_mode) return;
    char text[1920];
    uint32_t count = frame_profile.attempts;
    uint32_t divisor = count ? count : 1;
    int n = snprintf(text, sizeof(text),
        "\r\n耗时诊断文件：%s\r\n"
        "处理尝试=%lu；明细行=%lu；容量=%u；因容量丢弃明细=%lu（汇总仍包含它们）。\r\n"
        "结果码：0正常=%lu；1图像处理错误=%lu；2编码错误=%lu；3保存错误=%lu。\r\n"
        "下列均值按全部处理尝试计算；未执行的后续阶段记0，失败帧不会被排除。\r\n"
        "排队 平均=%lu us；最大=%lu us（帧完成至开始处理；取最新帧，应不超过一个帧周期约20000 us）。\r\n"
        "图像处理 平均=%lu us；最大=%lu us。\r\n"
        "绘图 平均=%lu us；最大=%lu us。\r\n"
        "JPEG编码 平均=%lu us；最大=%lu us。\r\n"
        "保存 平均=%lu us；最大=%lu us（AVI、原有DETECT文本、可能的DLG缓冲刷写）。\r\n"
        "处理总计 平均=%lu us；最大=%lu us（不含排队）。\r\n"
        "上述为墙钟耗时，包含中断抢占；帧完成时间不是曝光时刻。\r\n"
        "RAM追加平均=%lu cycles；最大=%lu cycles；CPU=%lu Hz。\r\n"
        "cycles只覆盖追加及汇总，不含全部计时开销；不是严格的纯CPU执行时间。\r\n"
        "耗时CSV导出=%lu us；导出失败=%lu；仅在采集结束后写入。\r\n"
        "JPEG后端：" JPEG_ENCODER_BACKEND "；质量=%u；4:2:0。\r\n"
        "JPEG累计重排=%lu us；轮询=%lu us（含FIFO搬运/中断）；最后错误=%lu；HAL错误=0x%08lX。\r\n"
        "TIMING中编码时间包含重排与硬件处理；未启用JPEG MDMA。\r\n",
        profile_path, (unsigned long)count, (unsigned long)frame_profile.stored,
        RECORD_PROFILE_CAPACITY, (unsigned long)frame_profile.dropped_rows,
        (unsigned long)frame_profile.result_count[0], (unsigned long)frame_profile.result_count[1],
        (unsigned long)frame_profile.result_count[2], (unsigned long)frame_profile.result_count[3],
        (unsigned long)(frame_profile.queue_sum / divisor), (unsigned long)frame_profile.queue_max,
        (unsigned long)(frame_profile.stage_sum[0] / divisor), (unsigned long)frame_profile.stage_max[0],
        (unsigned long)(frame_profile.stage_sum[1] / divisor), (unsigned long)frame_profile.stage_max[1],
        (unsigned long)(frame_profile.stage_sum[2] / divisor), (unsigned long)frame_profile.stage_max[2],
        (unsigned long)(frame_profile.stage_sum[3] / divisor), (unsigned long)frame_profile.stage_max[3],
        (unsigned long)(frame_profile.total_sum / divisor), (unsigned long)frame_profile.total_max,
        (unsigned long)(frame_profile.append_cycle_sum / divisor), (unsigned long)frame_profile.append_cycle_max,
        (unsigned long)SystemCoreClock, (unsigned long)profile_export_us, (unsigned long)profile_export_failed,
        DART_JPEG_QUALITY, (unsigned long)jpeg_hw_pack_us, (unsigned long)jpeg_hw_poll_us,
        (unsigned long)jpeg_hw_error, (unsigned long)jpeg_hw_hal_error);
    if (n < 0 || (unsigned)n >= sizeof(text) || write_exact(info, text, (UINT)n) != FR_OK) failed = 1;
    for (unsigned i = 0; i < DET_TIME_COUNT; ++i) {
        n = snprintf(text, sizeof(text), "识别分步 %s 平均=%lu us；最大=%lu us。\r\n",
            record_profile_detection_names[i],
            (unsigned long)(frame_profile.detection_sum[i] / divisor),
            (unsigned long)frame_profile.detection_max[i]);
        if (n < 0 || (unsigned)n >= sizeof(text) || write_exact(info, text, (UINT)n) != FR_OK) failed = 1;
    }
    unsigned kq100 = (unsigned)(GUIDE_KQ * 100.0f + 0.5f);
    unsigned pn_n100 = (unsigned)(GUIDE_PN_N * 100.0f + 0.5f);
    unsigned pn_rn100 = (unsigned)(GUIDE_PN_RATE_N * 100.0f + 0.5f);
    unsigned pn_rmax = (unsigned)(GUIDE_PN_RATE_MAX_DPS + 0.5f);
    unsigned pn_v10 = (unsigned)(GUIDE_PN_V0_MPS * 10.0f + 0.5f);
    unsigned pn_ay100 = (unsigned)(GUIDE_PN_AY_MAX_MPS2 * 100.0f + 0.5f);
    unsigned pn_q = (unsigned)(GUIDE_PN_KF_Q_ACC + 0.5f);
    unsigned pn_r1000 = (unsigned)(GUIDE_PN_KF_R_DEG2 * 1000.0f + 0.5f);
    n = snprintf(text, sizeof(text),
        "相机：%s；曝光：固定目标=%lu us；整数行=%lu；配置时长=%lu ns；曝光/增益回读通过=%lu；固定增益=%lu/16倍。\r\n"
        "RGB识别：G>=%u；2G-R-B>=%u；G-max(R,B)>=%u；原始绿色>=%u；最大面积=%u；封闭填孔=%u。\r\n"
        "绿色或中值支持不足%u像素时，绿色峰值须过信噪比；最多连续漏%u帧时，距上次命中>%u像素拒绝。\r\n"
        "TIMING诊断v1：命中记实际选中域，漏检记原始绿点最多的拒绝域；各类拒绝计数仅含最终搜索，255表示至少255。\r\n"
        "漏检高亮列：上次命中中心±16像素内Y>=245的点数，空白为未测。SNR：对比度>=%u且>=%u倍标准差（下限%u）；长宽比阈值=%u。Kq=%u.%02u /s。\r\n"
        "偏航导引：%s；N_rate=%u.%02u；r_max=%u dps；N'=%u.%02u；V0=%u.%u m/s；ay_max=%u.%02u m/s^2；KF2 Q=%u；R=%u.%03u；冻结=%lu ms/面积>=%u px；曝光提前=%lu ms；导引日志=%u条。\r\n"
        "视觉启动：帧完成相对触发>=%lu us；此前仅录像，DETECT路径=3、TIMING搜索模式=3、FILTER状态=9。\r\n"
        "飞行静默写卡：%lu ms（0~%lu ms 零写卡优先50Hz导引，出膛即RAM缓冲录像）；DLG峰值=%lu/%lu B（期中刷盘=%u）；VIDEO缓冲=%u帧 %lu/%lu B（跳过=%u）；DETECT峰值=%lu/%lu B（丢行=%u）。\r\n"
        "DETECT：路径0未检出、1中值支持充足、2弱候选；RGB为弱候选绿色峰值，未检出时记被拦截的最亮样本，未测为0。\r\n"
        "ROI：上帧外接矩形中心不变，宽高1.5倍向外取整，左右各至少扩%u像素、上下各至少扩%u像素后裁到图像边界；丢失/内部触边当帧回退全图。\r\n",
        camera_sensor_name(camera_detected_sensor()),
        (unsigned long)DART_CAMERA_EXPOSURE_US,(unsigned long)camera_exposure_lines_active(),
        (unsigned long)camera_exposure_ns_active(),(unsigned long)camera_exposure_verified,
        (unsigned long)camera_gain_q4_active(),
        DART_DET_G_MIN,2*DART_DET_GREEN_EXCESS_MIN,DART_DET_GREEN_MARGIN,DART_DET_SMALL_AREA_MIN,DART_DET_AREA_MAX,
        DART_DET_FILL_HOLES,DART_DET_AREA_MIN,DART_DET_KEEP_MISSES,DART_DET_SMALL_JUMP_PX,
        DART_DET_SNR_DELTA,DART_DET_SNR_K,DART_DET_SNR_SIGMA_FLOOR,DART_DET_ASPECT_MAX,
        kq100 / 100u, kq100 % 100u,
        GUIDE_YAW_MODE == 2 ? "方案B视线角速率PN-Rate" : (GUIDE_YAW_MODE == 1 ? "方案A过载反馈PN" : "比例追踪"),
        pn_rn100 / 100u, pn_rn100 % 100u, pn_rmax,
        pn_n100 / 100u, pn_n100 % 100u, pn_v10 / 10u, pn_v10 % 10u,
        pn_ay100 / 100u, pn_ay100 % 100u, pn_q,
        pn_r1000 / 1000u, pn_r1000 % 1000u,
        (unsigned long)(GUIDE_PN_FREEZE_US / 1000u), (unsigned)(GUIDE_PN_FREEZE_AREA_PX2 + 0.5f),
        (unsigned long)(GUIDE_CAM_EXP_LEAD_US / 1000u), saved_guide_logs,
        (unsigned long)guide_vision_start_us(automatic),
        (unsigned long)(automatic ? GUIDE_SD_QUIET_US / 1000u : 0u),
        (unsigned long)(automatic ? GUIDE_SD_QUIET_US / 1000u : 0u),
        (unsigned long)dart_spool_peak(&log_spool), (unsigned long)log_spool.total_cap, quiet_sd_flushes,
        quiet_vid_saved, (unsigned long)dart_spool_peak(&video_spool), (unsigned long)video_spool.total_cap, quiet_vid_drops,
        (unsigned long)dart_spool_peak(&det_spool), (unsigned long)det_spool.total_cap, quiet_det_drops,
        (unsigned)DART_DET_ROI_MIN_PADDING_X, (unsigned)DART_DET_ROI_MIN_PADDING_Y);
    if (n < 0 || (unsigned)n >= sizeof(text) || write_exact(info,text,(UINT)n) != FR_OK) failed = 1;
    uint32_t skipped = filter_log.status_count[GF_SKIPPED];
    uint32_t estimates = filter_log.attempts - skipped;
    uint32_t divisor_filter = estimates ? estimates : 1;
    n=snprintf(text,sizeof(text),
        "\r\n绿灯EKF：%s；模式=%s；x/y/vx/vy/s/ds；仅记录，不反馈ROI或控制。\r\n"
        "估计尝试=%lu；未启动=%lu；明细（含未启动）=%lu；容量丢弃=%lu；平均=%lu us；最大=%lu us；导出=%lu us；导出失败=%lu。\r\n"
        "估计耗时独立计入TIMING的EKF估计列及处理总计，不计入检测/绘图列。\r\n"
        "状态：等待=%lu；初始化=%lu；更新=%lu；仅预测=%lu；拒绝观测=%lu；丢失=%lu；重建=%lu；时间无效=%lu；数值重置=%lu。\r\n",
        filter_path,GREEN_FILTER_CALIBRATED_K>0 ? "已设置K，s单位1/m" : "未标定：K=首次面积，s为相对距离倒数",
        (unsigned long)estimates,(unsigned long)skipped,(unsigned long)filter_log.stored,(unsigned long)filter_log.dropped,
        (unsigned long)(filter_log.sum_us/divisor_filter),(unsigned long)filter_log.max_us,
        (unsigned long)filter_export_us,(unsigned long)filter_export_failed,
        (unsigned long)filter_log.status_count[0],(unsigned long)filter_log.status_count[1],
        (unsigned long)filter_log.status_count[2],(unsigned long)filter_log.status_count[3],
        (unsigned long)filter_log.status_count[4],(unsigned long)filter_log.status_count[5],
        (unsigned long)filter_log.status_count[6],(unsigned long)filter_log.status_count[7],
        (unsigned long)filter_log.status_count[8]);
    if(n<0 || (unsigned)n>=sizeof(text) || write_exact(info,text,(UINT)n)!=FR_OK)failed=1;
}
static void write_info(void)
{
    if (fs_disk_is_offline()) { failed = 1; return; }
    keepalive();
    FIL info;
    if (f_open(&info, info_path, FA_WRITE | FA_CREATE_NEW) != FR_OK) { failed = 1; return; }
    char text[2400];
    int n = snprintf(text, sizeof(text),
        "\xEF\xBB\xBF" "DART 自动记录器 " DART_RECORDING_VERSION "\r\n"
        "会话编号：%lu\r\n启动方式：%s\r\n结果：%s\r\n"
        "触发阈值：X 轴（机体长轴）加速度绝对值严格大于 " DART_AUTO_THRESHOLD_TEXT "，连续至少20ms。\r\n"
        "采集时间：触发确认后10秒；IMU另保留至多约0.2秒触发前数据。\r\n"
        "触发时刻：F103=%lu us；H750接收=%lu us（各自开机计时，无真实日期）。\r\n"
        "录像：320x240 MJPEG（视觉启动后检测绿灯，画外接矩形并标注中心）；保存帧数=%lu，JPEG编码失败=%lu。\r\n"
        "IMU原始记录=%lu条；CSV=%lu行；序号缺口=%lu。\r\n"
        "IMU队列溢出=%lu；串口CRC错误=%lu；UART错误=%lu。\r\n"
        "滚转PWM快照写入IMU.DLG=%u条，接收端丢弃=%u条。\r\n"
        "录像期间相机丢帧=%lu；无效帧=%lu；相机错误位=%lu。\r\n"
        "SD写盘：最大单次耗时=%lums；瞬断自动恢复=%lu次（失败=%lu次）。\r\n"
        "机载识别：评估帧=%lu；命中绿灯帧=%lu；中心坐标详见DETECT.CSV。\r\n"
        "处理耗时（累计）：图像处理=%lums；绘图=%lums；JPEG编码=%lums；保存=%lums；全帧=%lums。\r\n"
        "数据：IMU.CSV可直接用Excel打开，表头含单位；IMU.DLG保留原始数据和视频帧时间。\r\n"
        "CSV时间：以触发确认样本为0秒，负数表示触发前缓存。\r\n"
        "角速度单位：度/秒；加速度单位：g，1g=9.80665m/s^2，静止合量约1g。\r\n"
        "XYZ为传感器原始轴，尚未做机体坐标变换、零偏校准或姿态解算。\r\n"
        "有效标志位：1陀螺有效，2加速度有效，4加速度新数据，8陀螺新数据，16 SPI错误，32采样迟到。\r\n"
        "刷新位只是读取瞬间的状态；1000Hz为定时读取频率，六轴并非硬件同步采样。\r\n"
        "触发仅检测 X 轴（机体长轴）加速度绝对值，加速度合量列仅用于记录分析。\r\n"
        "视频帧时间为采集结束时间，非曝光开始时间；两个芯片时间由DLG同步包估算。\r\n"
        "文件时间不代表真实日期；每次上电只自动触发一次。完成后才可断电。\r\n",
        (unsigned long)session_token, automatic ? "加速度自动触发" : "电脑手动命令",
        failed ? "存在错误，请检查计数与原始日志" : "正常结束",
        (unsigned long)trigger_f1_us, (unsigned long)start_us,
        (unsigned long)saved_frames, (unsigned long)enc_fails,
        (unsigned long)saved_imu, (unsigned long)csv_rows, (unsigned long)imu_gaps,
        (unsigned long)(imu_overflows - session_imu_overflows),
        (unsigned long)(parser.errors - session_crc_errors), (unsigned long)(uart_errors - session_uart_errors),
        saved_roll, roll_drops,
        (unsigned long)(camera_drops - start_camera_drops), (unsigned long)(camera_invalid - start_camera_invalid),
        (unsigned long)camera_errors,
        (unsigned long)max_write_ms, (unsigned long)fs_disk_recoveries, (unsigned long)fs_disk_recovery_fails,
        (unsigned long)det_evals, (unsigned long)det_hits,
        (unsigned long)(t_detect_us / 1000), (unsigned long)(t_annotate_us / 1000),
        (unsigned long)(t_encode_us / 1000), (unsigned long)(t_write_us / 1000),
        (unsigned long)(t_frame_us / 1000));
    if (n < 0 || (unsigned)n >= sizeof(text) || write_exact(&info, text, (UINT)n) != FR_OK) failed = 1;
    write_profile_info(&info);
    keepalive();
    if (f_close(&info) != FR_OK) failed = 1;
}
static void close_session(void)
{
    /* 先解除自动控制，再排空录像。末帧仍可保存，但不能再发导引。 */
    state = SAVING; send_led();
    if (camera_running) { camera_stop(); camera_running = 0; }
    stop_stream(); drain_imu();
    if (camera_mode) {
        if (!failed && !fs_disk_is_offline()) flush_video_spool_all();
        const uint8_t *bytes; uint32_t n, time; int slot;
        while ((slot = camera_take(&bytes, &n, &time)) >= 0) {
            if (!failed) process_frame(bytes, time); camera_release((unsigned)slot);
        }
        if (!saved_frames) failed = 1;
    }
    if (video_open && saved_frames > 0 && !fs_disk_is_offline()) {
        /* 即使中途出现 IMU 溢出/相机异常等 failed，只要 SD 在线且已有完整帧，
         * 仍回到最后一个完整帧末尾补写 idx1 与 AVI 头，保证已录制的视频可正常播放。 */
        int vid_err = f_lseek(&video, 224u + movi_bytes) != FR_OK;
        uint8_t header[224], index[16]; memcpy(index, "idx1", 4); dart_put32(index + 4, saved_frames * 16);
        if (!vid_err && write_exact(&video, index, 8) != FR_OK) vid_err = 1;
        for (unsigned i = 0; i < saved_frames && !vid_err && !fs_disk_is_offline(); i++) {
            memcpy(index, "00dc", 4); dart_put32(index + 4, 16); dart_put32(index + 8, offsets[i]); dart_put32(index + 12, sizes[i]);
            if (write_exact(&video, index, 16) != FR_OK) vid_err = 1;
        }
        uint32_t bytes = (uint32_t)f_tell(&video);
        uint32_t span = saved_frames > 1 ? (uint32_t)((uint64_t)(last_frame - first_frame) * saved_frames / (saved_frames - 1)) : 40000;
        keepalive();
        if (!vid_err && !fs_disk_is_offline() && f_truncate(&video) != FR_OK) vid_err = 1;
        dart_avi_header(header, saved_frames, span, bytes, movi_bytes, biggest, 320, 240);
        keepalive();
        if (!vid_err && !fs_disk_is_offline() &&
            (f_lseek(&video, 0) != FR_OK || write_exact(&video, header, sizeof(header)) != FR_OK)) vid_err = 1;
        if (vid_err) failed = 1;
    }
    if (video_open) {
        keepalive();
        if (fs_disk_is_offline() || f_close(&video) != FR_OK) failed = 1;
        video_open = 0;
    }
    char summary[76];
    snprintf(summary, sizeof(summary), "END frames=%lu imu=%lu gaps=%lu fail=%u",
             (unsigned long)saved_frames, (unsigned long)saved_imu, (unsigned long)imu_gaps, failed);
    log_event(summary);
    if (log_open) {
        keepalive();
        if (fs_disk_is_offline() || flush_log() || f_truncate(&logfile) != FR_OK) failed = 1;
        keepalive();
        if (fs_disk_is_offline() || f_close(&logfile) != FR_OK) failed = 1;
        log_open = 0;
    }
    if (csv_open) {
        if (!fs_disk_is_offline()) {
            if (export_csv()) failed = 1;
            keepalive();
            if (fs_disk_is_offline() || f_truncate(&csvfile) != FR_OK) failed = 1;
            keepalive();
            if (fs_disk_is_offline() || f_close(&csvfile) != FR_OK) failed = 1;
        } else failed = 1;
        csv_open = 0;
    }
    if (det_open) {
        if (!fs_disk_is_offline()) {
            keepalive();
            if (flush_det_spool() || f_truncate(&detfile) != FR_OK) failed = 1;
            keepalive();
            if (fs_disk_is_offline() || f_close(&detfile) != FR_OK) failed = 1;
        } else failed = 1;
        det_open = 0;
    }
    if (camera_mode && !fs_disk_is_offline()) {
        uint32_t export_begin = board_micros();
        profile_export_failed = export_profile() != 0;
        profile_export_us = board_micros() - export_begin;
        if (profile_export_failed) failed = 1;
        export_begin=board_micros();filter_export_failed=export_filter()!=0;
        filter_export_us=board_micros()-export_begin;
        if(filter_export_failed)failed=1;
    } else if (camera_mode) {
        profile_export_failed = filter_export_failed = 1;
        failed = 1;
    }
    /* 转换完成后追加最终标记；FINAL覆盖采集、CSV转换和耗时导出的结果。 */
    keepalive();
    if (!fs_disk_is_offline() && f_open(&logfile, log_path, FA_WRITE | FA_OPEN_EXISTING) == FR_OK) {
        log_open = 1;
        if (f_lseek(&logfile, f_size(&logfile)) != FR_OK) failed = 1;
        snprintf(summary, sizeof(summary), "FINAL failed=%u csv_rows=%lu", failed, (unsigned long)csv_rows);
        log_event(summary); if (flush_log()) failed = 1;
        keepalive();
        if (f_close(&logfile) != FR_OK) failed = 1; log_open = 0;
    } else failed = 1;
    if (!fs_disk_is_offline()) write_info(); else failed = 1;
    keepalive();
    release_card(); state = failed ? ERROR_STATE : DONE; send_led();
    reply("SESSION END id=%06lX frames=%lu imu=%lu failed=%u",
          (unsigned long)session_token, (unsigned long)saved_frames, (unsigned long)saved_imu, failed);
    reply("SESSION FILE %s CSV=%lu", directory[0] ? directory : csv_path, (unsigned long)csv_rows);
    reply("SESSION ERR gaps=%lu qdrop=%lu crc=%lu uart=%lu write_ms=%lu sdrec=%lu",
          (unsigned long)imu_gaps, (unsigned long)(imu_overflows - session_imu_overflows),
          (unsigned long)(parser.errors - session_crc_errors), (unsigned long)(uart_errors - session_uart_errors),
          (unsigned long)max_write_ms, (unsigned long)fs_disk_recoveries);
}

static int select_paths(uint32_t token, unsigned auto_mode)
{
    directory[0] = 0;
    if (auto_mode) {
        /* FAT 8.3兼容目录：REC00001、REC00002……，永不覆盖已有记录。 */
        DIR root; FILINFO item; uint32_t maximum = 0;
        if (f_opendir(&root, "0:") != FR_OK) return -1;
        FRESULT result;
        while ((result = f_readdir(&root, &item)) == FR_OK && item.fname[0]) {
            if (strlen(item.fname) == 8 && !memcmp(item.fname, "REC", 3) && strspn(item.fname + 3, "0123456789") == 5) {
                uint32_t value = (uint32_t)strtoul(item.fname + 3, NULL, 10); if (value > maximum) maximum = value;
            }
        }
        f_closedir(&root); if (result != FR_OK || maximum >= 99999) return -1;
        session_token = maximum + 1; snprintf(directory, sizeof(directory), "REC%05lu", (unsigned long)session_token);
        if (f_mkdir(directory) != FR_OK) { directory[0] = 0; return -1; }
        snprintf(video_path, sizeof(video_path), "%s/VIDEO.AVI", directory);
        snprintf(log_path, sizeof(log_path), "%s/IMU.DLG", directory);
        snprintf(csv_path, sizeof(csv_path), "%s/IMU.CSV", directory);
        snprintf(info_path, sizeof(info_path), "%s/INFO.TXT", directory);
        snprintf(det_path, sizeof(det_path), "%s/DETECT.CSV", directory);
        snprintf(profile_path, sizeof(profile_path), "%s/TIMING.CSV", directory);
        snprintf(filter_path,sizeof(filter_path),"%s/FILTER.CSV",directory);
    } else {
        session_token = token;
        snprintf(video_path, sizeof(video_path), "D%06lX.AVI", (unsigned long)token);
        snprintf(log_path, sizeof(log_path), "D%06lX.DLG", (unsigned long)token);
        snprintf(csv_path, sizeof(csv_path), "D%06lX.CSV", (unsigned long)token);
        snprintf(info_path, sizeof(info_path), "D%06lX.TXT", (unsigned long)token);
        snprintf(det_path, sizeof(det_path), "D%06lX.DET", (unsigned long)token);
        snprintf(profile_path, sizeof(profile_path), "D%06lX.PRF", (unsigned long)token);
        snprintf(filter_path,sizeof(filter_path),"D%06lX.FLT",(unsigned long)token);
        FILINFO info;
        const char *paths[] = {video_path, log_path, csv_path, info_path, det_path, profile_path, filter_path};
        for (unsigned i = 0; i < sizeof(paths) / sizeof(paths[0]); i++)
            if (f_stat(paths[i], &info) != FR_NO_FILE) return -1;
    }
    return 0;
}
static void prepare_session(uint32_t token, unsigned auto_mode, unsigned use_camera)
{
    /* 准备失败时精确报出：哪个步骤(step) + FatFs/驱动错误码(code)。 */
    const char *step = "SD"; int code = 0;
    if (state == RECORDING || state == SAVING || usb_tf_connected() || !board_sd_ready()) { reply("ERR BUSY/USB/SD"); return; }
    automatic = auto_mode; camera_mode = use_camera; failed = 0;
    saved_frames = saved_imu = imu_gaps = movi_bytes = biggest = log_seq = max_write_ms = csv_rows = 0;
    dart_spool_init(&log_spool, flight_log_d2, sizeof(flight_log_d2), flight_log_axi, sizeof(flight_log_axi));
    dart_spool_init(&video_spool, flight_vid_axi, sizeof(flight_vid_axi), flight_vid_dtcm, sizeof(flight_vid_dtcm));
    dart_spool_init(&det_spool, flight_det_buf, sizeof(flight_det_buf), NULL, 0u);
    log_spool_draining = quiet_sd_flushes = quiet_det_drops = 0;
    quiet_vid_pre_cnt = quiet_vid_vis_cnt = quiet_vid_saved = quiet_vid_drops = 0;
    det_evals = det_hits = enc_fails = 0;
    t_detect_us = t_annotate_us = t_encode_us = t_write_us = t_frame_us = 0;
    record_profile_reset(&frame_profile); profile_export_us = profile_export_failed = 0;
    green_filter_reset(&filter_state);green_filter_log_reset(&filter_log);
    filter_export_us=filter_export_failed=0;
    det_reset_tracking(); det_reset_stats();
    pre_head = pre_count = 0; first_imu = 1; memset(&trigger, 0, sizeof(trigger));
    roll_head = roll_tail = roll_drops = saved_roll = 0;
    guide_att_reset(&guide_att); saved_guide_logs = 0;
    session_imu_overflows = imu_overflows; session_crc_errors = parser.errors; session_uart_errors = uart_errors;
    directory[0] = 0; state = PREPARING; send_led(); usb_tf_set_busy(1);
    fs_disk_session_reset();
    if (camera_mode) { keepalive(); step = "CAMCONF"; if ((code = camera_configure()) != 0) goto fail; }
    if (camera_mode) { keepalive(); step = "JPEG HW INIT"; if ((code = jpeg_hw_prepare(DART_JPEG_QUALITY)) != 0) goto fail; }
    keepalive(); step = "MOUNT"; if ((code = f_mount(&fs, "0:", 1)) != FR_OK) goto fail;
    mounted = 1; FATFS *volume; DWORD clusters;
    keepalive(); step = "GETFREE"; if ((code = f_getfree("0:", &clusters, &volume)) != FR_OK) goto fail;
    if ((uint64_t)clusters * volume->csize * 512 < 96u * 1024u * 1024u) { keepalive(); step = "SPACE"; code = -1; goto fail; }
    fs_disk_write_enabled = 1;
    keepalive(); step = "PATHS"; if (select_paths(token, auto_mode)) { code = -1; goto fail; }
    if (camera_mode) {
        keepalive(); step = "OPEN AVI"; if ((code = f_open(&video, video_path, FA_WRITE | FA_CREATE_NEW)) != FR_OK) goto fail;
        video_open = 1;
        keepalive(); step = "RESERVE AVI"; if ((code = f_expand(&video, 64u * 1024u * 1024u, 1)) != FR_OK) goto fail;
        uint8_t header[224] = {0};
        keepalive(); step = "WRITE AVI HDR"; if ((code = write_exact(&video, header, sizeof(header))) != FR_OK) goto fail;
    }
    keepalive(); step = "OPEN DLG"; if ((code = f_open(&logfile, log_path, FA_WRITE | FA_CREATE_NEW)) != FR_OK) goto fail;
    log_open = 1;
    keepalive(); step = "RESERVE DLG"; if ((code = f_expand(&logfile, 1024u * 1024u, 1)) != FR_OK) goto fail;
    keepalive(); step = "OPEN CSV"; if ((code = f_open(&csvfile, csv_path, FA_WRITE | FA_CREATE_NEW)) != FR_OK) goto fail;
    csv_open = 1;
    keepalive(); step = "RESERVE CSV"; if ((code = f_expand(&csvfile, 4u * 1024u * 1024u, 1)) != FR_OK) goto fail;
    keepalive(); step = "WRITE CSV HDR"; if ((code = write_exact(&csvfile, dart_imu_csv_header, (UINT)strlen(dart_imu_csv_header))) != FR_OK) goto fail;
    if (camera_mode) {
        /* 机载识别结果：每保存一帧写一行中心坐标，可直接用 Excel 打开。 */
        keepalive(); step = "OPEN DET"; if ((code = f_open(&detfile, det_path, FA_WRITE | FA_CREATE_NEW)) != FR_OK) goto fail;
        det_open = 1;
        keepalive(); step = "RESERVE DET"; if ((code = f_expand(&detfile, 64u * 1024u, 1)) != FR_OK) goto fail;
        static const char det_header[] = "\xEF\xBB\xBF帧号,帧时刻us,检出,质心X_像素,质心Y_像素,半径_像素,视线偏航_deg,视线俯仰_deg,"
                                         "识别路径,拦截跳点,峰值R,峰值G,峰值B,原始绿色_px,补孔_px,测量面积_px\r\n";
        keepalive(); step = "WRITE DET HDR"; if ((code = write_exact(&detfile, det_header, (UINT)strlen(det_header))) != FR_OK) goto fail;
    }
    log_event("VERSION " DART_RECORDING_VERSION);
    if(camera_mode)log_event(GREEN_FILTER_CALIBRATED_K>0 ?
        "FILTER EKF6 K=calibrated timestamp=capture log=FILTER.CSV" :
        "FILTER EKF6 K=first_area s=relative timestamp=capture log=FILTER.CSV");
    if (camera_mode) {
        char config[72];
        snprintf(config,sizeof(config),"VISION start_us=%lu guide_us=%lu auto=%u pn=%u",
            (unsigned long)guide_vision_start_us(automatic), (unsigned long)GUIDE_START_US, automatic,
            (unsigned)GUIDE_YAW_MODE);
        log_event(config);
        snprintf(config,sizeof(config),"CAM sensor=%s",camera_sensor_name(camera_detected_sensor()));
        log_event(config);
        snprintf(config,sizeof(config),"EXP us=%lu lines=%lu raw=%lu verify=%lu gain_q4=%lu",
            (unsigned long)DART_CAMERA_EXPOSURE_US,(unsigned long)camera_exposure_lines_active(),
            (unsigned long)camera_exposure_raw_active(),(unsigned long)camera_exposure_verified,
            (unsigned long)camera_gain_q4_active());
        log_event(config);
        snprintf(config,sizeof(config),"RGB g=%u excess=%u margin=%u area=%u..%u pad_x=%u pad_y=%u fill=%u",
            DART_DET_G_MIN,DART_DET_GREEN_EXCESS_MIN,DART_DET_GREEN_MARGIN,DART_DET_AREA_MIN,DART_DET_AREA_MAX,
            (unsigned)DART_DET_ROI_MIN_PADDING_X,(unsigned)DART_DET_ROI_MIN_PADDING_Y,DART_DET_FILL_HOLES);
        log_event(config);
    }
    if (camera_mode) log_event("JPEG " JPEG_ENCODER_BACKEND " quality=75 subsampling=420");
    log_event("gyro=1000Hz/2000dps accel=1600Hz/24g image=320x240/YUV422 fps=measured");
    { char cfg[96]; snprintf(cfg, sizeof(cfg), "CONFIG threshold_mg=%u hold_us=%u duration_us=%lu pre=200",
        DART_AUTO_THRESHOLD_MG, DART_AUTO_HOLD_US, (unsigned long)DART_AUTO_DURATION_US); log_event(cfg); }
    if (camera_mode) { keepalive(); step = "CAMSTART"; if ((code = camera_start()) != 0) goto fail; camera_running = 1; }
    imu_head = imu_tail = 0;
    last_imu_rx = last_good_frame = prepare_us = board_micros(); dart_imu_session_begin(&imu_session);
    wire_send(DART_COMMAND, "IMU WATCH", 9); sync_request();
    reply("SESSION PREPARE auto=%u id=%06lX", automatic, (unsigned long)session_token);
    return;
fail:
    failed = 1; cancel_preparation(); state = ERROR_STATE; send_led();
    reply("ERR PREPARE step=%s code=%d", step, code);
}
static void status(void)
{
    /* 每个串口包最多80字节；版本号独立于计数，避免长计数截断状态。 */
    reply("DART H750 v=" DART_RECORDING_VERSION " state=%s sd=%u cam=%s",
          state_names[state], board_sd_ready(), camera_sensor_name(camera_detected_sensor()));
    reply("RECORD frames=%lu imu=%lu", (unsigned long)saved_frames, (unsigned long)saved_imu);
    reply("AUTO threshold=%umg hold=%ums duration=%us fired=%u disabled=%u",
          DART_AUTO_THRESHOLD_MG, DART_AUTO_HOLD_US / 1000u, DART_AUTO_DURATION_US / 1000000u, auto_fired, auto_disabled);
    reply("DET eval=%lu hit=%lu encfail=%lu", (unsigned long)det_evals,
          (unsigned long)det_hits, (unsigned long)enc_fails);
    reply("JPEG " JPEG_ENCODER_BACKEND " err=%lu hal=%08lX",
          (unsigned long)jpeg_hw_error, (unsigned long)jpeg_hw_hal_error);
    reply("TIME det=%lums ann=%lums enc=%lums write=%lums frame=%lums",
          (unsigned long)(t_detect_us / 1000), (unsigned long)(t_annotate_us / 1000),
          (unsigned long)(t_encode_us / 1000), (unsigned long)(t_write_us / 1000),
          (unsigned long)(t_frame_us / 1000));
    reply("ERR cam=%lu drop=%lu imuq=%lu crc=%lu uart=%lu", (unsigned long)camera_errors,
          (unsigned long)camera_drops, (unsigned long)imu_overflows, (unsigned long)parser.errors, (unsigned long)uart_errors);
}
static void command(char *text)
{
    unsigned token, seconds; char tail;
    if (!strncmp(text, "PING ", 5)) reply("PONG %s", text + 5);
    else if (!strcmp(text, "STATUS") || !strcmp(text, "AUTO STATUS")) status();
    else if (!strcmp(text, "STOP") || !strcmp(text, "AUTO OFF")) {
        auto_disabled = 1;
        if (state == RECORDING) { end_us = board_micros(); close_session(); }
        else if (state == PREPARING || state == ARMED) { cancel_preparation(); state = DISARMED; send_led(); }
        else { if (state == WAIT_BOOT) state = DISARMED; reply("OK IDLE AUTO_OFF"); }
    } else if (!strcmp(text, "AUTO ARM")) {
        if (auto_fired || state == RECORDING || state == SAVING) reply("ERR AUTO ONE_SHOT; reboot to rearm");
        else { if (state == PREPARING || state == ARMED) cancel_preparation(); auto_disabled = 0; prepare_session(0, 1, 1); }
    } else if ((sscanf(text, "START %x %u %c", &token, &seconds, &tail) == 2 ||
                sscanf(text, "LOG START %x %u %c", &token, &seconds, &tail) == 2) && token <= 0xFFFFFF && seconds == 10) {
        if (state == PREPARING || state == ARMED) cancel_preparation();
        auto_disabled = 1; prepare_session(token, 0, strncmp(text, "LOG ", 4) != 0);
    } else if (!strcmp(text, "CAM ID") && state != RECORDING && state != PREPARING && state != ARMED && !usb_tf_connected()) camera_command("ID");
    else if (!strcmp(text, "CAM SIGNAL") && state != RECORDING && state != PREPARING && state != ARMED && !usb_tf_connected()) camera_command("SIGNAL");
    else if (!strcmp(text, "CAM TIMING") && state != RECORDING && state != PREPARING && state != ARMED && !usb_tf_connected()) camera_timing();
    else if (!strcmp(text, "CAM INIT") && state != RECORDING && state != PREPARING && state != ARMED && !usb_tf_connected()) {
        int result = camera_configure();
        reply("CAM CONFIG result=%d sensor=%s", result, camera_sensor_name(camera_detected_sensor()));
        if (!result) camera_timing();
    }
    else if (!strcmp(text, "DISK") && state != RECORDING && state != SAVING && state != PREPARING && !usb_tf_connected()) {
        uint32_t d[13];
        int bad = fs_disk_probe(d);
        reply("DISK ready=%lu sectors=%lu scanned=%lu part_off=%lu cardstate=%lu preverr=%lx",
              (unsigned long)d[0], (unsigned long)d[1], (unsigned long)d[2],
              (unsigned long)d[3], (unsigned long)d[4], (unsigned long)d[5]);
        reply("DISK rawread=%lu lasterr=%lx b0=%02X%02X%02X%02X sig=%04lX%s",
              (unsigned long)d[6], (unsigned long)d[7],
              (unsigned)d[8] & 0xFF, (unsigned)(d[8] >> 8) & 0xFF,
              (unsigned)(d[8] >> 16) & 0xFF, (unsigned)(d[8] >> 24) & 0xFF,
              (unsigned long)d[12], bad ? " FAIL" : " OK");
    }
    else reply("COMMANDS STATUS AUTO OFF/ARM START/LOG START <6HEX> 10 STOP CAM ID DISK");
}
static void process_replies(void)
{
    while (reply_tail != reply_head) {
        dart_packet p = replies[reply_tail]; reply_tail = (reply_tail + 1) & 7;
        if (p.type == DART_COMMAND) { char text[DART_PAYLOAD_MAX + 1]; memcpy(text, p.data, p.length); text[p.length] = 0; command(text); }
    }
}

int main(void)
{
    SCB_EnableICache(); HAL_Init();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    g_boot_stage = 1; uart_init();
    int clock = board_clock_start(); g_boot_stage = 2; uart_init();
    HAL_Delay(200); int storage = board_storage_start(); g_boot_stage = 3;
    fs_disk_set_keepalive(keepalive);
    __HAL_RCC_D2SRAM1_CLK_ENABLE(); __HAL_RCC_D2SRAM2_CLK_ENABLE(); __HAL_RCC_D2SRAM3_CLK_ENABLE(); __DSB();
    HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0); uart_init(); usb_tf_start();
    g_boot_stage = 4; uint32_t boot_tick = HAL_GetTick();
    reply("BOOT Dart AutoRecord H750 " DART_RECORDING_VERSION " clock=%d storage=%d", clock, storage);
    if (clock || storage) state = ERROR_STATE;
    dart_spool_init(&log_spool, flight_log_d2, sizeof(flight_log_d2), flight_log_axi, sizeof(flight_log_axi));
    dart_spool_init(&video_spool, flight_vid_axi, sizeof(flight_vid_axi), flight_vid_dtcm, sizeof(flight_vid_dtcm));
    dart_spool_init(&det_spool, flight_det_buf, sizeof(flight_det_buf), NULL, 0u);
    for (;;) {
        process_replies();
        if (HAL_GetTick() - last_led_sent >= 500) send_led();
        /* 电脑在原生USB端连接时只读卡，避免拿起板子读文件时误触发。 */
        if (usb_tf_connected() && (state == WAIT_BOOT || state == PREPARING || state == ARMED)) {
            if (state == PREPARING || state == ARMED) cancel_preparation();
            state = USB_READER; send_led();
        }
        if (state == WAIT_BOOT && !auto_disabled && HAL_GetTick() - boot_tick >= 2500) prepare_session(0, 1, 1);
        if (state == PREPARING || state == ARMED || state == RECORDING) {
            drain_imu();
            if (state == RECORDING && !failed && !flight_quiet_now(board_micros())) {
                /* 静默窗结束后按块刷盘（DLG 8 KB -> DETECT -> VIDEO 逐帧），每步写完立刻排空串口 IMU。 */
                if (dart_spool_used(&log_spool) >= 8192u ||
                    (log_spool_draining && dart_spool_used(&log_spool) > 0u)) {
                    flush_log_chunk(8192u);
                    if (!dart_spool_used(&log_spool)) log_spool_draining = 0;
                    drain_imu();
                } else if (det_open && dart_spool_used(&det_spool) > 0u) {
                    flush_det_spool();
                    drain_imu();
                } else if (video_open && dart_spool_used(&video_spool) > 0u) {
                    flush_video_spool_one();
                    drain_imu();
                }
            }
            const uint8_t *bytes; uint32_t n, time; int slot = camera_mode ? camera_take(&bytes, &n, &time) : -1;
            if (slot >= 0) {
                last_good_frame = board_micros();
                if (state == RECORDING) process_frame(bytes, time);
                camera_release((unsigned)slot);
            }
            if (sync_ready && log_open) {
                uint8_t pair[12]; dart_put32(pair, sync_sent); dart_put32(pair + 4, sync_f1_time); dart_put32(pair + 8, sync_ready_time);
                log_packet(18, sync_ready_time, pair, 12); sync_ready = 0; sync_pending = 0;
            }
            if (state == PREPARING && imu_session.started && pre_count && (!camera_mode || camera_frames)) {
                if (automatic) { state = ARMED; memset(&trigger, 0, sizeof(trigger)); reply("AUTO READY threshold=%umg hold=%ums folder=%s",
              DART_AUTO_THRESHOLD_MG, DART_AUTO_HOLD_US / 1000u, directory); send_led(); }
                else { unsigned latest = (pre_head + DART_AUTO_PRE_SAMPLES - 1) % DART_AUTO_PRE_SAMPLES; begin_recording(&pre_trigger[latest]); }
            }
            if (state == PREPARING && (uint32_t)(board_micros() - prepare_us) > 2000000u) failed = 1;
            if (state == ARMED || state == RECORDING) {
                if ((uint32_t)(board_micros() - sync_sent) > 1000000u && !sync_pending) sync_request();
                if (sync_pending && (uint32_t)(board_micros() - sync_sent) > 100000u) sync_pending = 0;
                if (dart_is_stale(board_micros(), last_imu_rx, 1000000u) ||
                    (camera_mode && dart_is_stale(board_micros(), last_good_frame, 1000000u)) || camera_errors) failed = 1;
                if (imu_overflows != session_imu_overflows) failed = 1;
            }
            if (state == RECORDING && (failed || (int32_t)(board_micros() - end_us) >= 0)) close_session();
            else if (failed && (state == PREPARING || state == ARMED)) {
                cancel_preparation(); state = ERROR_STATE; send_led(); reply("ERR AUTO IMU/CAMERA/QUEUE; not armed");
            }
        }
    }
}
