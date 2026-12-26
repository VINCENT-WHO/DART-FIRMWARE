/* 用真实 YUYV 输入走生产检测；另用独立参考逐点检查拓扑及面积矩。 */
#include "../h750/green_detector.c"
#include <assert.h>
#include <stdio.h>

static uint8_t frame[W*H*2], saved[sizeof(frame)];
static dart_detection_diag diag;
static uint32_t ticks;
static uint32_t fake_us(void) { return ++ticks; }
static void blank(void)
{
    for (int i = 0; i < W*H*2; i += 4) {
        frame[i] = frame[i+2] = 20;
        frame[i+1] = frame[i+3] = 128;
    }
}
/* 相邻像素共享色度。Y=165 通过绿色阈值，Y=255 即便与绿点配对也不通过。 */
static void pixel(int x, int y, int luma)
{
    int i = y*W+x;
    frame[2*i] = (uint8_t)luma;
    if (luma == 165) frame[2*(i & ~1)+1] = frame[2*(i & ~1)+3] = 116;
}
static void ring(int x, int y, int w, int h, int core)
{
    for (int j = 0; j < h; ++j) for (int i = 0; i < w; ++i)
        pixel(x+i, y+j, (!i || !j || i == w-1 || j == h-1) ? 165 : core);
}
static dart_detection run(unsigned mode, int found, int expect_fill)
{
    dart_detection d; dart_detection_timing t;
    memcpy(saved, frame, sizeof(frame));
    assert(!green_detect_profiled(frame, &d, &t, fake_us));
    assert(!memcmp(saved, frame, sizeof(frame)));
    assert(t.search_mode == mode && d.found == found);
    assert(t.stage_us[DET_TIME_MASKS] == (mode == DET_SEARCH_FALLBACK ? 2u : 1u));
    assert((t.stage_us[DET_TIME_FILL] != 0) == expect_fill);
    diag = t.diag;
    return d;
}
static void check_box(dart_detection d, int x, int y, int w, int h, int green)
{
    assert(d.box_x == x && d.box_y == y && d.box_w == w && d.box_h == h);
    assert(d.green_area_px == green && d.score_x10000 == green*10000);
    assert(d.area_q8 == w*h*256);
    assert(d.center_x_q16 == (2*x+w-1)*32768 && d.center_y_q16 == (2*y+h-1)*32768);
}
static void check_frames(void)
{
    /* 一像素薄边；白芯和实心目标的面积、质心和 ROI 必须相同。 */
    det_reset_tracking(); blank(); ring(101,90,6,6,255);
    dart_detection d = run(DET_SEARCH_FULL,1,1);
    check_box(d,101,90,6,6,20);
    assert(next_region.x0 == 69 && next_region.y0 == 66 && next_region.x1 == 139 && next_region.y1 == 120);
    blank(); ring(101,90,6,6,165); check_box(run(DET_SEARCH_ROI,1,0),101,90,6,6,36);
    blank(); ring(103,94,6,6,255); check_box(run(DET_SEARCH_ROI,1,1),103,94,6,6,20);
    /* ROI 截边后只能用当帧全图结果，不得拿 ROI 的边界封口。 */
    blank(); ring(137,94,10,10,255); check_box(run(DET_SEARCH_FALLBACK,1,1),137,94,10,10,36);
    /* 偏心多孔、不同亮度以及外接白条。外部白光不得被吸入。 */
    det_reset_tracking(); blank(); ring(80,60,16,10,165);
    for (int y=61;y<68;++y) for (int x=81;x<87;++x) pixel(x,y,255);
    for (int y=65;y<69;++y) for (int x=91;x<95;++x) pixel(x,y,20);
    for (int y=60;y<70;++y) for (int x=96;x<150;++x) pixel(x,y,255);
    check_box(run(DET_SEARCH_FULL,1,1),80,60,16,10,160-42-16);
    /* 画面贴边：中间开一格通向图外，孔必须保持全空。 */
    det_reset_tracking(); blank(); ring(0,0,10,10,255); pixel(0,5,255);
    d=run(DET_SEARCH_FULL,1,1); assert(d.green_area_px==35 && d.area_q8==35*256);
    /* 对角边依然闭合，四联通外部不能斜穿。缺角保持原样。 */
    det_reset_tracking(); blank(); ring(W-8,H-8,8,8,255); pixel(W-8,H-8,255);
    d=run(DET_SEARCH_FULL,1,1); assert(d.green_area_px==27 && d.area_q8==63*256);
    assert(d.box_x==W-8 && d.box_y==H-8 && d.box_w==8 && d.box_h==8);
    /* 10×10 空心框不能靠填孔压过 7×7 实心块。 */
    det_reset_tracking(); blank(); ring(40,20,10,10,255); ring(100,80,7,7,165);
    check_box(run(DET_SEARCH_FULL,1,1),100,80,7,7,49);
    /* 超大封闭区域拒绝后，其内部独立候选仍能被找到。 */
    det_reset_tracking(); blank(); ring(0,0,100,100,20); ring(33,30,8,8,165);
    check_box(run(DET_SEARCH_FULL,1,1),33,30,8,8,64);
    assert(diag.reason == DET_DIAG_HIT && diag.raw_px == 64 && diag.box_x == 33);
    assert(diag.components == 2 && diag.rejected[DET_REJ_FILL_MAX] == 1);
    /* 原始仅8点的菱形，补完应有13点，不能借此跳过位置检查。 */
    blank(); for (int y=-2;y<=2;++y) for (int x=-2;x<=2;++x)
        if ((x<0?-x:x)+(y<0?-y:y)==2) pixel(200+x,150+y,165);
    d=run(DET_SEARCH_FALLBACK,0,0); assert(d.jump_blocked && !d.area_q8);
    det_reset_tracking();d=run(DET_SEARCH_FULL,1,1);
    assert(d.green_area_px==8 && d.area_q8==13*256 && d.source==DET_WEAK);
    /* 没有绿边的纯白斑，不运行填孔。 */
    det_reset_tracking(); blank(); for(int y=0;y<60;++y) for(int x=20;x<80;++x) pixel(x,y,255);
    run(DET_SEARCH_FULL,0,0);
    assert(diag.reason == DET_DIAG_EMPTY && diag.bright_px == UINT16_MAX);

    /* 独立构造先命中、两帧绿边开口、再闭合。局部与全图不能重复计数。 */
    det_reset_tracking(); blank(); ring(100,90,6,6,255);
    run(DET_SEARCH_FULL,1,1);
    assert(diag.raw_px == 20 && diag.measured_px == 36 && diag.bright_px == UINT16_MAX);
    blank(); ring(100,90,6,6,20);
    for (int x=100;x<106;++x) pixel(x,90,20);
    pixel(102,92,255); pixel(210,180,165);
    for (unsigned i=0;i<2;++i) {
        d = run(i ? DET_SEARCH_FULL : DET_SEARCH_FALLBACK,0,1);
        assert(!d.area_q8 && !d.green_area_px && !d.box_w && !d.jump_blocked);
        if (!i) assert(diag.roi_reason == DET_REJ_SPARSE);
        assert(diag.reason == DET_REJ_SPARSE && diag.snr_status == DET_SNR_PASS);
        assert(diag.components == 2 && diag.green_px == 15 && diag.bright_px == 1);
        assert(diag.rejected[DET_REJ_TINY] == 1 && diag.rejected[DET_REJ_SPARSE] == 1);
        assert(diag.raw_px == 14 && diag.measured_px == 14 && diag.support == 2);
        assert(diag.box_x == 100 && diag.box_y == 91 && diag.box_w == 6 && diag.box_h == 5);
    }
    blank(); ring(100,90,6,6,255); run(DET_SEARCH_FULL,1,1);
    assert(diag.reason == DET_DIAG_HIT && !diag.rejected[DET_REJ_SPARSE]);
    det_reset_tracking(); blank(); ring(0,0,100,100,20); run(DET_SEARCH_FULL,0,1);
    assert(diag.reason == DET_REJ_FILL_MAX && diag.raw_px == 396 && diag.measured_px == 10000);
}

/* 穷举 4×4 的全部 65536 种掩膜：从框外逐轮传播至稳定，不复用生产栈算法。 */
static void exhaustive(void)
{
    const detection_region b = {27,23,31,27};
    for (unsigned bits=0; bits<65536; ++bits) {
        unsigned outside=0, prev;
        for (int i=0;i<16;++i) {
            int idx=(b.y0+i/4)*W+b.x0+i%4;
            green_mask[idx]=(bits>>i)&1 ? COMPONENT : (i%2 ? RAW_GREEN : 0);
        }
        do {
            prev=outside;
            outside=(0xf99fu | (prev>>4) | (prev<<4) | ((prev&0x7777u)<<1) |
                     ((prev&0xeeeeu)>>1)) & ~bits & 0xffffu;
        } while (prev!=outside);
        moments m=fill_enclosed(&b), ref={0};
        for (int i=0;i<16;++i) {
            int x=b.x0+i%4, y=b.y0+i/4;
            assert(!!(green_mask[y*W+x] & OUTSIDE) == (int)((outside>>i)&1));
            if (!(outside & (1u<<i))) { ref.area++; ref.sx+=x; ref.sy+=y; }
        }
        assert(m.area==ref.area && m.sx==ref.sx && m.sy==ref.sy);
    }
    /* 极大开放区域会用到延迟位图；不得留下虚假内部。 */
    memset(green_mask,0,sizeof(green_mask)); memset(deferred,0xff,sizeof(deferred));
    green_mask[0]=green_mask[W*H-1]=COMPONENT;
    moments m=fill_enclosed(&full_region);
    assert(m.area==2 && m.sx==W-1 && m.sy==H-1);
}
int main(void)
{
    check_frames(); exhaustive();
    puts("PASS: enclosed fill, raw contour/ROI, gating, 65536 masks and exact moments");
    return 0;
}
