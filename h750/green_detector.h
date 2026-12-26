#ifndef DART_GREEN_DETECTOR_H
#define DART_GREEN_DETECTOR_H
/* 机载RGB绿色区域识别，输入Y0 Cb Y1 Cr；与主机回放共用。 */
#include <stdint.h>
#define DART_DET_WIDTH 320
#define DART_DET_HEIGHT 240
#define DART_DET_PIXELS (DART_DET_WIDTH * DART_DET_HEIGHT)
/* 8位RGB：G阈值后，剔除白灰及没有绿色优势的像素。 */
#define DART_DET_G_MIN 140
#define DART_DET_GREEN_EXCESS_MIN 20  /* G-(R+B)/2 >= 20 */
#define DART_DET_GREEN_MARGIN 8      /* G 还须分别高于 R、B，排除黄、青和单边偏色 */
#define DART_DET_MEDIAN_KERNEL 3
/* 按原始绿色证据筛选；填孔不能把小目标抬过信噪比或跳点门限。 */
#define DART_DET_AREA_MIN 10u
#define DART_DET_SMALL_AREA_MIN 3u
/* 只有当前连通域的原始绿色像素能提供峰值。
 * 对比度 = 框内绿色像素最大 G - 环带背景均值；sigma 为环带标准差，下限 4。
 * 判据：对比度 >= DELTA 且 对比度 >= K*sigma。 */
#define DART_DET_SNR_K 5
#define DART_DET_SNR_DELTA 25
#define DART_DET_SNR_SIGMA_FLOOR 4
#define DART_DET_SNR_RING 6
/* 仅填充被本连通域封闭的内部。0=仅统计原始绿色，不做向外吸白。 */
#define DART_DET_FILL_HOLES 1
#define DART_DET_AREA_MAX (DART_DET_PIXELS * 8u / 100u)
/* ROI 左右、上下各自的最小留边。大目标按宽高的 1/4 扩展，再裁到图像边界。 */
#define DART_DET_ROI_MIN_PADDING_X 32
#define DART_DET_ROI_MIN_PADDING_Y 24
/* 仅限制弱小候选；保留最近实测位置，不用预测点替代本帧观测。 */
#define DART_DET_SMALL_JUMP_PX 48
#define DART_DET_KEEP_MISSES 3u       /* 以实际处理帧计，非相机标称帧率 */
/* 闸1：色度判据（新增，与原有条件相与）。真绿光 Cr 明显低于 128，白光≈128。
 * Cr = (p[..]-128)+128，即 YUV 中的 Cr 原始值；0 表示关闭该判据。 */
#define DART_DET_CHROMA_CR_MAX 0      /* 0=关闭（真目标 Cr≈138，110 会全漏） */
/* 闸3：长条排除（新增）。长宽比 >= 该值且面积够大时判为灯管之类的干扰；
 * 0 表示关闭。面积门槛避免误伤远处小目标。 */
#define DART_DET_ASPECT_MAX 4
#define DART_DET_ASPECT_AREA_MIN 0u    /* 0=长宽比对所有面积生效 */
#if DART_DET_ASPECT_AREA_MIN > 0
#define DART_DET_ASPECT_APPLIES(px) ((px) >= DART_DET_ASPECT_AREA_MIN)
#else
#define DART_DET_ASPECT_APPLIES(px) (1)
#endif

enum { DET_NONE, DET_SUPPORTED, DET_WEAK, DET_SKIPPED };
/* 一次检测的结果；坐标为像素单位，原点在图像左上，X 向右、Y 向下。
 * 质心使用16位小数的定点信息（Q16），统计原始轮廓及封闭内部。 */
typedef struct {
    int found;          /* 1=检出主候选，0=本帧无目标 */
    int32_t center_x_q16;   /* 质心 X，Q16 定点（像素） */
    int32_t center_y_q16;   /* 质心 Y，Q16 定点（像素） */
    int radius;         /* 黄圈半径由质心到包围盒最远角点计算，像素 */
    int box_x, box_y;   /* 外接矩形左上角，像素 */
    int box_w, box_h;   /* 外接矩形尺寸，像素 */
    int32_t area_q8;    /* 测量面积（原始绿色 + 补入孔洞），Q8 定点 */
    int circularity_x500;  /* 兼容字段，RGB面积策略固定为0 */
    int green_fraction_x10000; /* 兼容字段，RGB面积策略固定为0 */
    int32_t score_x10000;  /* 原始绿色像素数*10000，不按填充量加分 */
    uint16_t green_area_px; /* 当前连通域的原始绿色像素数，不含补入部分 */
    uint8_t source;        /* DET_SKIPPED 为录像占位，区别于已搜索但未检出的 DET_NONE */
    uint8_t jump_blocked;  /* 最终搜索中是否拦截过远处小候选 */
    uint8_t peak_r, peak_g, peak_b; /* 小目标原始绿色峰值；无命中时为被拦截的最亮样本，未测为0 */
} dart_detection;

/* 在 YUV422 帧上执行完整检测。返回 0 成功，非 0 参数错误。 */
int green_detect(const uint8_t *yuv422, dart_detection *out);
/* 单路跨帧ROI与短时位置记忆：新会话/换输入源时重置，下一帧全图搜索。
 * 检出后以包围盒中心扩展，分别应用水平、垂直最小留边，越界直接裁边。
 * 局部丢失或触碰内部边界时当帧回退全图。 */
void det_reset_tracking(void);

/* 分阶段墙钟耗时；同一帧多个候选在对应阶段累加，未执行阶段为0。
 * 时钟由调用方提供（微秒、uint32_t回绕），算法本身仍不依赖HAL。 */
enum {
    DET_TIME_INIT, DET_TIME_MASKS, DET_TIME_MEDIAN_GREEN, DET_TIME_SCAN,
    DET_TIME_FLOOD, DET_TIME_AREA, DET_TIME_SCORE, DET_TIME_FILL, DET_TIME_COUNT
};
enum { DET_SEARCH_FULL, DET_SEARCH_ROI, DET_SEARCH_FALLBACK, DET_SEARCH_SKIPPED };
/* 仅供内录，不参与候选排序和跨帧记忆。回退时只统计最终全图，另存局部回退原因。 */
enum {
    DET_REJ_TINY, DET_REJ_RAW_MAX, DET_REJ_ASPECT, DET_REJ_SNR, DET_REJ_JUMP,
    DET_REJ_FILL_MAX, DET_REJ_SPARSE, DET_REJ_COUNT,
    DET_DIAG_EMPTY, DET_DIAG_HIT, DET_DIAG_EDGE
};
enum { DET_SNR_OFF, DET_SNR_PASS, DET_SNR_NO_SAMPLE, DET_SNR_CONTRAST, DET_SNR_NOISE };
typedef struct {
    uint32_t green_px, raw_px, measured_px; /* 搜索域总绿点、代表域绿点、填孔后面积（未到该步为0） */
    uint16_t components, box_x, box_w;
    uint16_t bright_px; /* 漏检时上次命中附近的高亮点数；UINT16_MAX=未采样 */
    uint8_t box_y, box_h, support, peak_g, bg_mean, bg_sigma;
    uint8_t reason, roi_reason, snr_status;
    uint8_t rejected[DET_REJ_COUNT]; /* 每类饱和于255；同帧可有多个不同原因 */
} dart_detection_diag;

typedef struct {
    uint32_t stage_us[DET_TIME_COUNT];
    uint16_t search_x, search_y, search_w, search_h; /* 本帧最初搜索框，全图坐标 */
    uint32_t search_mode; /* 0全图，1局部，2局部后回退全图，3未启动 */
    dart_detection_diag diag;
} dart_detection_timing;
int green_detect_profiled(const uint8_t *yuv422, dart_detection *out,
                          dart_detection_timing *timing, uint32_t (*now_us)(void));

/* 把检测结果显示到 YUV422 帧上：黄色外接矩形、红十字、红点与中心坐标文本。
 * found=0 时只在左上角绘制 NOT FOUND。坐标文本单位为像素。 */
void green_annotate(uint8_t *yuv422, const dart_detection *det,
                    int frame_index, int32_t time_ms_q8);

/* 导出调试计数（单位：次）。 */
extern volatile uint32_t det_eval_frames, det_found_frames, det_max_us;
extern volatile uint32_t det_draw_max_us;
void det_reset_stats(void);

#endif
