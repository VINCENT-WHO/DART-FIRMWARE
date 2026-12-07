/* 机载标注绘制：只画几何标记——黄色包围盒、红色质心点、白色光心点，
 * 以及光心到质心的细线。不写任何文字，避免遮挡目标或增加判读负担。
 * 光心坐标来自 camera_intrinsics.h（320x240 标定结果）。 */
#include "green_detector.h"
#include "camera_intrinsics.h"

#define W DART_DET_WIDTH
#define H DART_DET_HEIGHT

/* 绘图用的光心：若整帧已旋转 180° 成正置，光心坐标也要跟着换到旋转后的位置。 */
#if DART_VIDEO_ROTATE_180
#define DRAW_CX (W - 1 - DART_CAM_CX_I)
#define DRAW_CY (H - 1 - DART_CAM_CY_I)
#else
#define DRAW_CX DART_CAM_CX_I
#define DRAW_CY DART_CAM_CY_I
#endif

/* OV5640 YUV422 字节序：Y0 Cb Y1 Cr。写一个像素时把它与共享色度的
 * 相邻像素同步改色（4:2:2 水平成对），线条粗细因此有 1~2 像素不均。 */
static void set_pixel(uint8_t *frame, int x, int y, uint8_t yv, uint8_t cb, uint8_t cr)
{
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    int idx = y * W + x;
    frame[idx * 2] = yv;
    frame[(idx ^ 1) * 2] = yv;
    uint8_t *c = frame + (idx & ~1) * 2;
    c[1] = cb; c[3] = cr;
}

/* 画布颜色（BT.601 全幅 YCbCr）：
 * 黄 (B=0,G=255,R=255) -> Y=225 Cb=1   Cr=149
 * 红 (B=0,G=0,R=255)   -> Y=76  Cb=85  Cr=255
 * 白                    -> Y=235 Cb=128 Cr=128 */
#define YEL_Y 225, 1, 149
#define RED_Y 76, 85, 255
#define WHT_Y 235, 128, 128

static void draw_box(uint8_t *frame, int x, int y, int w, int h,
                     uint8_t yv, uint8_t cb, uint8_t cr)
{
    if (w <= 0 || h <= 0) return;
    for (int xx = x; xx < x + w; ++xx) {
        set_pixel(frame, xx, y, yv, cb, cr);
        set_pixel(frame, xx, y + h - 1, yv, cb, cr);
    }
    for (int yy = y + 1; yy < y + h - 1; ++yy) {
        set_pixel(frame, x, yy, yv, cb, cr);
        set_pixel(frame, x + w - 1, yy, yv, cb, cr);
    }
}

/* Bresenham 细线：从光心到目标质心，单像素宽。 */
static void draw_line(uint8_t *frame, int x0, int y0, int x1, int y1,
                      uint8_t yv, uint8_t cb, uint8_t cr)
{
    int dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int dy = y1 > y0 ? y1 - y0 : y0 - y1;
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;
    for (int n = 0; n <= W + H; n++) {
        set_pixel(frame, x0, y0, yv, cb, cr);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx) { err += dx; y0 += sy; }
    }
}

void green_annotate(uint8_t *yuv422, const dart_detection *det,
                    int frame_index, int32_t time_ms_q8)
{
    (void)frame_index;
    (void)time_ms_q8;
    if (!det->found) return;
    int cx = det->center_x_q16 >> 16;
    int cy = det->center_y_q16 >> 16;
    /* 光心到质心的连线，并在光心（旋转后位置）画 3x3 白点。 */
    draw_line(yuv422, DRAW_CX, DRAW_CY, cx, cy, WHT_Y);
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
            set_pixel(yuv422, DRAW_CX + dx, DRAW_CY + dy, WHT_Y);
    /* 目标包围盒。 */
    draw_box(yuv422, det->box_x, det->box_y, det->box_w, det->box_h, YEL_Y);
    /* 质心红点（3x3）。 */
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
            set_pixel(yuv422, cx + dx, cy + dy, RED_Y);
}
