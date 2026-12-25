/* 合成帧测试：验证“小光斑+高峰值信噪比”能被接受，同时不误检噪声。 */
#include "green_detector.h"
#include <stdio.h>
#include <string.h>

#define W 320
#define H 240
#define FRAME (W * H * 2)

static unsigned char buf[FRAME];

static void fill(unsigned y, unsigned u, unsigned v)
{
    for (int i = 0; i < W * H; i += 2) {
        buf[i * 2] = (unsigned char)y;
        buf[i * 2 + 1] = (unsigned char)u;
        buf[i * 2 + 2] = (unsigned char)y;
        buf[i * 2 + 3] = (unsigned char)v;
    }
}
static void dot(int cx, int cy, int r, unsigned y, unsigned u, unsigned v)
{
    for (int dy = -r; dy <= r; dy++) for (int dx = -r; dx <= r; dx++) {
        int x = cx + dx, yy = cy + dy;
        if (x < 0 || x >= W || yy < 0 || yy >= H) continue;
        int i = yy * W + x;
        buf[(i & ~1) * 2 + 1] = (unsigned char)u;
        buf[(i & ~1) * 2 + 3] = (unsigned char)v;
        buf[i * 2] = (unsigned char)y;
        buf[(i ^ 1) * 2] = (unsigned char)y;
    }
}

int main(void)
{
    dart_detection d;
    int fail = 0;

    /* 2x2 绿点，峰值 G=142。均值 100.5 时，标准差为 0.5，不能截断成均值 100 后再平方。 */
    const int levels[][3] = {{100,100,1},{101,101,1},{100,101,1},{90,111,0},
                             {117,117,1},{117,118,0}};
    for (unsigned j = 0; j < sizeof(levels)/sizeof(levels[0]); ++j) {
        fill(levels[j][0], 128, 128);
        for (int i = 2; i < FRAME; i += 4) buf[i] = (uint8_t)levels[j][1];
        dot(100, 100, 0, 112, 100, 100);
        dot(100, 101, 0, 112, 100, 100);
        det_reset_tracking();
        if (green_detect(buf, &d) || d.found != levels[j][2] ||
            (d.found && d.area_q8 != 4*256)) {
            fprintf(stderr, "SNR regression: background %d/%d found=%d\n",
                    levels[j][0], levels[j][1], d.found);
            fail = 1;
        }
    }

    /* 1) 小亮点，峰值信噪比高，应检出 */
    fill(20, 128, 128);
    dot(100, 100, 1, 200, 100, 70);
    det_reset_tracking();
    green_detect(buf, &d);
    printf("case1 small bright dot: found=%d area=%d\n", d.found, d.area_q8 >> 8);
    if (!d.found) fail = 1;

    /* 2) 均匀背景（无目标） -> 不应检出 */
    fill(20, 128, 128);
    det_reset_tracking();
    green_detect(buf, &d);
    printf("case2 empty: found=%d\n", d.found);
    if (d.found) fail = 1;

    /* 3) 大面积光斑（30x30） -> 应检出（原有路径不受影响） */
    fill(20, 128, 128);
    dot(160, 120, 15, 200, 100, 70);
    det_reset_tracking();
    green_detect(buf, &d);
    printf("case3 large blob: found=%d area=%d\n", d.found, d.area_q8 >> 8);
    if (!d.found || (d.area_q8 >> 8) < 100) fail = 1;

    /* 4) 白芯+绿边：6×5 外框，绿色边缘24像素，内部6像素必须全部计入。 */
    fill(20, 128, 128);
    dot(200, 100, 1, 255, 128, 128);   /* YUYV 像素对取整后，两侧绿边之间余 2×3 白芯。 */
    {
        for (int dx = -2; dx <= 2; dx++) { dot(200 + dx, 100 - 2, 0, 200, 100, 70); dot(200 + dx, 100 + 2, 0, 200, 100, 70); }
        for (int dy = -1; dy <= 1; dy++) { dot(200 - 2, 100 + dy, 0, 200, 100, 70); dot(200 + 2, 100 + dy, 0, 200, 100, 70); }
    }
    det_reset_tracking();
    green_detect(buf, &d);
    printf("case4 white core + green ring: found=%d area=%d\n", d.found, d.area_q8 >> 8);
    if (!d.found || d.green_area_px != 24 || (d.area_q8 >> 8) != 30) fail = 1;

    /* 5) 纯白斑（周围没有绿色） -> 不应并入，不应检出 */
    fill(20, 128, 128);
    dot(80, 180, 2, 255, 128, 128);
    det_reset_tracking();
    green_detect(buf, &d);
    printf("case5 pure white blob: found=%d\n", d.found);
    if (d.found) fail = 1;

    puts(fail ? "FAIL" : "PASS");
    return fail;
}
