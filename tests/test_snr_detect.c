/* 主机测试：逐帧跑 green_detect，统计检出率与面积。 */
#include "green_detector.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define W 320
#define H 240
#define FRAME (W * H * 2)

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s raw.yuyv [max_frames]\n", argv[0]); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror("open"); return 1; }
    int max_frames = argc > 2 ? atoi(argv[2]) : 100000;
    uint8_t *buf = malloc(FRAME);
    if (!buf) return 1;
    int frames = 0, found = 0;
    long area_sum = 0;
    int areas[4096], narea = 0;
    while (frames < max_frames && fread(buf, 1, FRAME, f) == FRAME) {
        dart_detection det;
        if (green_detect(buf, &det) != 0) break;
        frames++;
        if (det.found) {
            found++;
            int area = det.area_q8 >> 8;
            area_sum += area;
            if (narea < 4096) areas[narea++] = area;
        }
    }
    fclose(f);
    printf("frames=%d found=%d (%.0f%%)\n", frames, found, 100.0 * found / (frames ? frames : 1));
    if (narea) {
        int min = areas[0], max = areas[0];
        for (int i = 1; i < narea; i++) { if (areas[i] < min) min = areas[i]; if (areas[i] > max) max = areas[i]; }
        printf("area min=%d max=%d mean=%.1f\n", min, max, (double)area_sum / narea);
    }
    free(buf);
    return 0;
}
