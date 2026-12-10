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
#define DART_DET_MEDIAN_KERNEL 3
/* 面积为滤波后8连通域的绿色像素数，不含白色孔洞。
 * 当前取 10：降低进光量后光斑变小，需要更小的面积门槛；
 * 更小的目标（3~9 px）由中值前的峰值判据兜底。 */
#define DART_DET_AREA_MIN 10u
/* 小目标中值前峰值判据：面积 3~AREA_MIN-1 的原始连通域，若峰值相对
 * 环带背景的对比度足够大则记为候选，仅在正常流程未检出时采用。 */
#define DART_DET_SMALL_AREA_MIN 3u
/* 峰值信噪比补充判据：面积不足 AREA_MIN 的候选，如果相对局部背景
 * 的峰值对比度足够大，也允许通过（用于远距离小光斑）。
 * 对比度 = 包围盒内最大 G - 环带背景均值；sigma 为环带标准差，下限 4。
 * 判据：对比度 >= DELTA 且 对比度 >= K*sigma。 */
#define DART_DET_SNR_K 5
#define DART_DET_SNR_DELTA 25
#define DART_DET_SNR_SIGMA_FLOOR 4
#define DART_DET_SNR_RING 6
/* 白芯并入：中心过曝成白色时（R≈G≈B≈255）绿色判据只剩一圈细边，面积忽大忽小。
 * 把"亮度高、色度接近中性、且与绿色像素相邻"的像素并回绿色连通域，
 * 使面积恢复为整个光斑。只影响面积，不改变绿色阈值本身。 */
#define DART_DET_WHITE_Y_MIN 200
#define DART_DET_WHITE_CHROMA_MAX 24   /* |Cb-128| 与 |Cr-128| 都 <= 该值 */
#define DART_DET_WHITE_PASSES 0        /* 0=不做白芯并入（避免把灯管吸成大目标） */
#define DART_DET_WHITE_MARK 128u       /* 掩膜内的"白色候选"标记 */
#define DART_DET_AREA_MAX (DART_DET_PIXELS * 8u / 100u)
/* ROI每侧至少扩展10像素；更大目标仍按原尺寸1/4扩展，最后裁到图像边界。 */
#define DART_DET_ROI_MIN_PADDING 10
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

/* 一次检测的结果；坐标为像素单位，原点在图像左上，X 向右、Y 向下。
 * 质心使用16位小数的定点信息（Q16），统计绿色连通域内像素。 */
typedef struct {
    int found;          /* 1=检出主候选，0=本帧无目标 */
    int32_t center_x_q16;   /* 质心 X，Q16 定点（像素） */
    int32_t center_y_q16;   /* 质心 Y，Q16 定点（像素） */
    int radius;         /* 黄圈半径由质心到包围盒最远角点计算，像素 */
    int box_x, box_y;   /* 外接矩形左上角，像素 */
    int box_w, box_h;   /* 外接矩形尺寸，像素 */
    int32_t area_q8;    /* 绿色连通域像素数，Q8 定点 */
    int circularity_x500;  /* 兼容字段，RGB面积策略固定为0 */
    int green_fraction_x10000; /* 兼容字段，RGB面积策略固定为0 */
    int32_t score_x10000;  /* 绿色像素数*10000，仅供调试 */
} dart_detection;

/* 在 YUV422 帧上执行完整检测。返回 0 成功，非 0 参数错误。 */
int green_detect(const uint8_t *yuv422, dart_detection *out);
/* 单路跨帧ROI：新会话/换输入源时重置，下一帧全图搜索。
 * 检出后按包围盒中心放大1.5倍且每侧至少扩10像素；越界直接裁边。
 * 局部丢失或触碰内部边界时当帧回退全图。 */
void det_reset_tracking(void);

/* 分阶段墙钟耗时；同一帧多个候选在对应阶段累加，未执行阶段为0。
 * 时钟由调用方提供（微秒、uint32_t回绕），算法本身仍不依赖HAL。 */
enum {
    DET_TIME_INIT, DET_TIME_MASKS, DET_TIME_MEDIAN_GREEN, DET_TIME_SCAN,
    DET_TIME_FLOOD, DET_TIME_AREA, DET_TIME_SCORE, DET_TIME_COUNT
};
enum { DET_SEARCH_FULL, DET_SEARCH_ROI, DET_SEARCH_FALLBACK };
typedef struct {
    uint32_t stage_us[DET_TIME_COUNT];
    uint16_t search_x, search_y, search_w, search_h; /* 本帧最初搜索框，全图坐标 */
    uint32_t search_mode; /* 0全图，1局部，2局部后回退全图；耗时含两轮 */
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
