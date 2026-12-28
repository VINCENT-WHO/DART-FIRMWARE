/* RGB绿灯识别：YUYV转RGB -> 绿色8连通域 -> 局部中值支持度、信噪比和跳点筛选。
 * 仅在候选原框内补齐封闭孔洞，颜色证据与测量面积分开。
 * 检出后按包围盒和水平、垂直最小留边跨帧搜索，丢失/截断时回退全图。
 * 输入只读，不依赖HAL；矩形/文字由green_annotate另行绘制。 */
#include "green_detector.h"
#include <string.h>
#include <math.h>

#if defined(__arm__)
#define DART_DET_AXI __attribute__((section(".camera_buffer"), aligned(32)))
#define DART_DET_D2 __attribute__((section(".camera_d2"), aligned(32)))
#define DART_DET_D3 __attribute__((section(".camera_d3"), aligned(32)))
#else
#define DART_DET_AXI
#define DART_DET_D2
#define DART_DET_D3
#endif
#define W DART_DET_WIDTH
#define H DART_DET_HEIGHT
#ifndef DART_DET_C_UV_SWAP
#define DART_DET_C_UV_SWAP 0
#endif

/* 在同一张掩膜上复用三个标志。只有本连通域是墙，不能借相邻目标封口。 */
enum { RAW_GREEN = 1, COMPONENT = 2, OUTSIDE = 4 };
static uint8_t green_mask[DART_DET_PIXELS] DART_DET_AXI;
static uint8_t med_rows_a[3][W] DART_DET_D2;
static int32_t flood_stack[16384] DART_DET_D3;
/* 栈满时存储已发现但未展开的像素，保证大区域完整消费，不切碎成假目标。 */
static uint8_t deferred[(DART_DET_PIXELS + 7) / 8] DART_DET_D2;
typedef struct { int x0, y0, x1, y1; } detection_region; /* 右/下界不包含 */
static const detection_region full_region = {0, 0, W, H};
static detection_region next_region = {0, 0, W, H};
/* ROI 丢失即回退全图，但不能同时忘掉上一次灯位。只记已输出的实测点。 */
static struct { int32_t x_q16, y_q16; unsigned misses, valid; } last_hit;
void det_reset_tracking(void)
{
    next_region = full_region;
    memset(&last_hit, 0, sizeof(last_hit));
}

static int region_is_full(const detection_region *r)
{
    return r->x0 == 0 && r->y0 == 0 && r->x1 == W && r->y1 == H;
}
static detection_region expand_box(const dart_detection *d)
{
    /* 各边向外扩原尺寸的 1/4，向上取整并按轴设置最小留边。
     * 先扩再裁，触边时不把另一侧向内平移。 */
    int px = (d->box_w + 3) / 4, py = (d->box_h + 3) / 4;
    if (px < DART_DET_ROI_MIN_PADDING_X) px = DART_DET_ROI_MIN_PADDING_X;
    if (py < DART_DET_ROI_MIN_PADDING_Y) py = DART_DET_ROI_MIN_PADDING_Y;
    detection_region r = {d->box_x - px, d->box_y - py,
        d->box_x + d->box_w + px, d->box_y + d->box_h + py};
    if (r.x0 < 0) r.x0 = 0; if (r.y0 < 0) r.y0 = 0;
    if (r.x1 > W) r.x1 = W; if (r.y1 > H) r.y1 = H;
    return r;
}
static int box_touches_inner_edge(const dart_detection *d, const detection_region *r)
{
    return (r->x0 > 0 && d->box_x == r->x0) ||
        (r->y0 > 0 && d->box_y == r->y0) ||
        (r->x1 < W && d->box_x + d->box_w == r->x1) ||
        (r->y1 < H && d->box_y + d->box_h == r->y1);
}
volatile uint32_t det_eval_frames, det_found_frames, det_max_us, det_draw_max_us;
void det_reset_stats(void)
{
    det_eval_frames = det_found_frames = det_max_us = det_draw_max_us = 0;
}

static inline int column_votes(const uint8_t *a, const uint8_t *b, const uint8_t *c, int i)
{
    return !!(a[i] & COMPONENT) + !!(b[i] & COMPONENT) + !!(c[i] & COMPONENT);
}

/* 3x3 滑动中值：只数当前连通域的支持点，达到门限即停，绝不改写轮廓。
 * limit=0 用于对 0/255 掩膜做完整中值回归；255 也含有 COMPONENT 位。 */
static unsigned median3_region(uint8_t *mask, uint8_t rows[3][W],
                               const detection_region *roi, unsigned limit)
{
    unsigned votes = 0;
    uint8_t *r0 = rows[0], *r1 = rows[1], *r2 = rows[2];
    /* 框外一圈只读邻居；只在物理图像边缘复制。 */
    int xbase = roi->x0 > 0 ? roi->x0 - 1 : 0;
    int xend = roi->x1 < W ? roi->x1 + 1 : W;
    size_t width = (size_t)(xend - xbase);
    int above = roi->y0 > 0 ? roi->y0 - 1 : 0;
    int below = roi->y0 + 1 < H ? roi->y0 + 1 : H - 1;
    memcpy(r0, mask + above * W + xbase, width);
    memcpy(r1, mask + roi->y0 * W + xbase, width);
    memcpy(r2, mask + below * W + xbase, width);
    for (int y = roi->y0; y < roi->y1; y++) {
        uint8_t *dst = mask + y * W;
        int center_x = roi->x0 - xbase;
        int right_x = (roi->x0 + 1 < W ? roi->x0 + 1 : W - 1) - xbase;
        int left = column_votes(r0,r1,r2,0);
        int center = column_votes(r0,r1,r2,center_x);
        int right = column_votes(r0,r1,r2,right_x);
        int ones = left + center + right;
        for (int x = roi->x0; x < roi->x1; x++) {
            if (limit) {
                if (ones >= 5 && ++votes == limit) return votes;
            } else dst[x] = ones >= 5 ? 255 : 0;
            if (x + 1 < roi->x1) {
                int incoming_x = (x + 2 < W ? x + 2 : W - 1) - xbase;
                int incoming = column_votes(r0,r1,r2,incoming_x);
                ones += incoming - left;
                left = center; center = right; right = incoming;
            }
        }
        if (y + 1 < roi->y1) {
            /* 轮换指针而非覆盖原图行；新读取的y+2行尚未写入输出。
             * 到底边时复制最后一行，使上下左右均采用边界复制语义。 */
            uint8_t *reuse = r0; r0 = r1; r1 = r2; r2 = reuse;
            int next = y + 2 < H ? y + 2 : H - 1;
            memcpy(r2, mask + next * W + xbase, width);
        }
    }
    return votes;
}

/* 所有路径共用同一颜色判据。仅约束均值时，纯黄、纯青也能通过。 */
static inline int is_green(int r, int g, int b, int cr)
{
    return g >= DART_DET_G_MIN && 2*g-r-b >= 2*DART_DET_GREEN_EXCESS_MIN &&
           g-r >= DART_DET_GREEN_MARGIN && g-b >= DART_DET_GREEN_MARGIN &&
           (!DART_DET_CHROMA_CR_MAX || cr+128 <= DART_DET_CHROMA_CR_MAX);
}
static inline int clip8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

/* 按像素对共享色度计算RGB，BT.601全幅，与JPEG打包一致。 */
static void build_green_mask(const uint8_t *frame, const detection_region *roi)
{
    /* 候选在 ROI 边上时，中值行缓存也只读本帧数据。 */
    int x0 = roi->x0 > 0 ? roi->x0-1 : 0, x1 = roi->x1 < W ? roi->x1+1 : W;
    int y0 = roi->y0 > 0 ? roi->y0-1 : 0, y1 = roi->y1 < H ? roi->y1+1 : H;
    for (int row = y0; row < y1; ++row) for (int x = x0 & ~1; x < x1; x += 2) {
        int i = row * W + x; /* YUYV色度必须按偶数列配对，ROI可从奇数列开始。 */
        const uint8_t *p = frame + i * 2;
        int cb = (int)p[DART_DET_C_UV_SWAP ? 3 : 1] - 128;
        int cr = (int)p[DART_DET_C_UV_SWAP ? 1 : 3] - 128;
        int dr = (91881 * cr + 32768) >> 16;
        int dg = (22554 * cb + 46802 * cr + 32768) >> 16;
        int db = (116130 * cb + 32768) >> 16;
        for (int k = 0; k < 2; ++k) {
            if (x + k < x0 || x + k >= x1) continue;
            int y = p[k * 2];
            green_mask[i + k] = is_green(clip8(y+dr), clip8(y-dg), clip8(y+db), cr) ? RAW_GREEN : 0;
        }
    }
}

/* 遍历绿色和外部背景共用原有栈。极大区域栈满时才启用位图，避免每帧清全图。 */
typedef struct { unsigned top; int pending; } pixel_stack;
static inline void push_pixel(pixel_stack *s, int idx)
{
    if (s->top < sizeof(flood_stack) / sizeof(flood_stack[0])) {
        flood_stack[s->top++] = idx;
    } else {
        if (s->pending == DART_DET_PIXELS) memset(deferred, 0, sizeof(deferred));
        deferred[idx >> 3] |= (uint8_t)(1u << (idx & 7));
        if (idx < s->pending) s->pending = idx;
    }
}
static inline int pop_pixel(pixel_stack *s)
{
    if (s->top) return flood_stack[--s->top];
    int idx = s->pending;
    deferred[idx >> 3] &= (uint8_t)~(1u << (idx & 7));
    do { ++s->pending; } while (s->pending < DART_DET_PIXELS &&
        !(deferred[s->pending >> 3] & (1u << (s->pending & 7))));
    return idx;
}

typedef struct { uint32_t area; int64_t sx, sy; } moments;
static moments flood_component(int x, int y, detection_region *box, const detection_region *roi)
{
    *box = (detection_region){x, y, x+1, y+1};
    moments m = {0};
    pixel_stack s = {0, DART_DET_PIXELS};
    green_mask[y*W+x] = COMPONENT;
    push_pixel(&s, y*W+x);
    while (s.top || s.pending < DART_DET_PIXELS) {
        int idx = pop_pixel(&s);
        x = idx % W; y = idx / W;
        m.area++; m.sx += x; m.sy += y;
        if (x < box->x0) box->x0 = x;
        if (y < box->y0) box->y0 = y;
        if (x >= box->x1) box->x1 = x+1;
        if (y >= box->y1) box->y1 = y+1;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            int nx = x + dx, ny = y + dy;
            if (nx < roi->x0 || nx >= roi->x1 || ny < roi->y0 || ny >= roi->y1) continue;
            int next = ny * W + nx;
            if (green_mask[next] != RAW_GREEN) continue;
            green_mask[next] = COMPONENT;
            push_pixel(&s, next);
        }
    }
    return m;
}

static inline void visit_outside(pixel_stack *s, int idx)
{
    if (green_mask[idx] & (COMPONENT | OUTSIDE)) return;
    green_mask[idx] |= OUTSIDE; /* 其他候选的 RAW_GREEN 位保留，稍后仍可参与选择。 */
    push_pixel(s, idx);
}

/* 外框内四边的非本域点都是外部种子，沿上下左右扩展。封闭内部就是
 * 框内集合减去外部：整孔计入面积及一阶矩，不依赖白色、深度或迭代次数。
 * 只算几何量，不把填充点写成绿色，避免影响后续候选或下一帧 ROI。 */
static moments fill_enclosed(const detection_region *b)
{
    int l = b->x0, r = b->x1 - 1, t = b->y0, bottom = b->y1 - 1;
    pixel_stack s = {0, DART_DET_PIXELS};
    for (int x = l; x <= r; ++x) {
        visit_outside(&s, t*W+x); visit_outside(&s, bottom*W+x);
    }
    for (int y = t+1; y < bottom; ++y) {
        visit_outside(&s, y*W+l); visit_outside(&s, y*W+r);
    }
    uint32_t area = (uint32_t)((r-l+1)*(bottom-t+1));
    moments m = {area, (int64_t)area*(l+r)/2, (int64_t)area*(t+bottom)/2};
    while (s.top || s.pending < DART_DET_PIXELS) {
        int idx = pop_pixel(&s), x = idx % W, y = idx / W;
        --m.area; m.sx -= x; m.sy -= y;
        if (x > l) visit_outside(&s, idx-1);
        if (x < r) visit_outside(&s, idx+1);
        if (y > t) visit_outside(&s, idx-W);
        if (y < bottom) visit_outside(&s, idx+W);
    }
    return m;
}

typedef struct {
    dart_detection_timing *timing;
    uint32_t (*now_us)(void);
    uint32_t last;
    unsigned stage;
} detection_clock;
static void timing_next(detection_clock *clock, unsigned stage)
{
    if (!clock->timing) return;
    uint32_t now = clock->now_us();
    clock->timing->stage_us[clock->stage] += now - clock->last;
    clock->last = now; clock->stage = stage;
}
/* SNR 看原始绿像素而非框内任意亮点；背景仍统计全部像素的 G。 */
typedef struct { uint8_t r, g, b; } green_peak;
static int sample_g(const uint8_t *frame, int x, int y, green_peak *peak)
{
    int i = y * W + x;
    const uint8_t *p = frame + (i & ~1) * 2;
    int cb = (int)p[DART_DET_C_UV_SWAP ? 3 : 1] - 128;
    int cr = (int)p[DART_DET_C_UV_SWAP ? 1 : 3] - 128;
    int luma = p[(i & 1) * 2];
    int g = clip8(luma - ((22554 * cb + 46802 * cr + 32768) >> 16));
    if (peak && g > peak->g) {
        int r = clip8(luma + ((91881 * cr + 32768) >> 16));
        int b = clip8(luma + ((116130 * cb + 32768) >> 16));
        if (is_green(r, g, b, cr)) *peak = (green_peak){r, g, b};
    }
    return g;
}
/* 保留原判定的整数统计；只对最终记入日志的候选计算显示用的均值和标准差。 */
typedef struct { uint32_t n, sum; int64_t variance_n2; } snr_stats;
static int snr_check(const uint8_t *frame, int bx, int by, int bw, int bh,
                     green_peak *peak, snr_stats *stats)
{
    int x0 = bx - DART_DET_SNR_RING, y0 = by - DART_DET_SNR_RING;
    int x1 = bx + bw + DART_DET_SNR_RING, y1 = by + bh + DART_DET_SNR_RING;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > W) x1 = W;
    if (y1 > H) y1 = H;
    for (int y = by; y < by + bh; ++y) for (int x = bx; x < bx + bw; ++x)
        if (green_mask[y*W+x] == COMPONENT) sample_g(frame, x, y, peak);
    if (!peak->g) return DET_SNR_NO_SAMPLE;
    int64_t sum = 0, sum2 = 0;
    uint32_t n = 0;
    for (int y = y0; y < y1; ++y) for (int x = x0; x < x1; ++x) {
        if (x >= bx && x < bx + bw && y >= by && y < by + bh) continue;
        int g = sample_g(frame, x, y, NULL);
        sum += g; sum2 += (int64_t)g * g; n++;
    }
    if (!n) return DET_SNR_NO_SAMPLE;
    /* 保留分母 n，避免先取整均值把背景的亮度误差放大为噪声。
     * 两边都非负才能平方。即使按全图 76800 个 8 位样本和 K<=12 也不溢出 int64。 */
    int64_t contrast_n = (int64_t)peak->g * n - sum;
    int64_t variance_n2 = sum2 * n - sum * sum;
    *stats = (snr_stats){n, (uint32_t)sum, variance_n2};
    if (contrast_n < (int64_t)DART_DET_SNR_DELTA * n ||
        contrast_n < (int64_t)DART_DET_SNR_K * DART_DET_SNR_SIGMA_FLOOR * n) return DET_SNR_CONTRAST;
    return contrast_n * contrast_n >= variance_n2 * DART_DET_SNR_K * DART_DET_SNR_K
        ? DET_SNR_PASS : DET_SNR_NOISE;
}
/* 两个坐标都在 320×240 内，Q16 的平方和使用 64 位。 */
static int small_jump(int32_t x_q16, int32_t y_q16)
{
    if (!last_hit.valid) return 0;
    int64_t dx = x_q16 - last_hit.x_q16, dy = y_q16 - last_hit.y_q16;
    int64_t limit = (int64_t)DART_DET_SMALL_JUMP_PX << 16;
    return dx*dx + dy*dy > limit*limit;
}

/* 每个搜索域只做一次二值化。原始绿点数决定同帧排名，孔洞不提供颜色证据。 */
static void detect_region(const uint8_t *frame, dart_detection *out,
                          const detection_region *roi, detection_clock *clock)
{
    memset(out, 0, sizeof(*out));
    dart_detection_diag *diag = clock->timing ? &clock->timing->diag : NULL;
    if (diag) *diag = (dart_detection_diag){.reason = DET_DIAG_EMPTY, .bright_px = UINT16_MAX};
    snr_stats selected = {0};
    timing_next(clock, DET_TIME_MASKS);
    build_green_mask(frame, roi);
    timing_next(clock, DET_TIME_SCAN);
    for (int y = roi->y0; y < roi->y1; ++y) for (int x = roi->x0; x < roi->x1; ++x) {
        if (green_mask[y*W+x] != RAW_GREEN) continue;
        timing_next(clock, DET_TIME_FLOOD);
        detection_region box;
        moments raw = flood_component(x, y, &box, roi);
        timing_next(clock, DET_TIME_AREA);
        int bx = box.x0, by = box.y0, bw = box.x1-bx, bh = box.y1-by;
        unsigned reason = DET_DIAG_EMPTY, support = 0, snr = DET_SNR_OFF;
        green_peak peak = {0};
        snr_stats stats = {0};
        moments measured = {0};
        if (raw.area < DART_DET_SMALL_AREA_MIN) { reason = DET_REJ_TINY; goto candidate_done; }
        if (raw.area > DART_DET_AREA_MAX) { reason = DET_REJ_RAW_MAX; goto candidate_done; }
#if DART_DET_ASPECT_MAX
        if (DART_DET_ASPECT_APPLIES(raw.area) &&
            (bw >= DART_DET_ASPECT_MAX*bh || bh >= DART_DET_ASPECT_MAX*bw)) {
            reason = DET_REJ_ASPECT; goto candidate_done;
        }
#endif
        /* 小光斑直接走严格路径。较大的稀疏绿边也不能靠补白绕开弱点保护。 */
        if (raw.area >= DART_DET_AREA_MIN) {
            timing_next(clock, DET_TIME_MEDIAN_GREEN);
            support = median3_region(green_mask, med_rows_a, &box, DART_DET_AREA_MIN);
            timing_next(clock, DET_TIME_AREA);
        }
        int weak = support < DART_DET_AREA_MIN;
        if (weak) {
            snr = snr_check(frame, bx, by, bw, bh, &peak, &stats);
            if (snr != DET_SNR_PASS) { reason = DET_REJ_SNR; goto candidate_done; }
        }
        if (weak && small_jump((int32_t)((raw.sx << 16) / raw.area),
                                (int32_t)((raw.sy << 16) / raw.area))) {
            reason = DET_REJ_JUMP;
            out->jump_blocked = 1;
            /* 未选中任何目标时保留被拦截点中最亮的绿色样本，绝不输出其坐标。 */
            if (!out->found && peak.g > out->peak_g) {
                out->peak_r = peak.r; out->peak_g = peak.g; out->peak_b = peak.b;
            }
            goto candidate_done;
        }
        if (raw.area <= out->green_area_px) goto candidate_done;
        measured = raw;
        if (DART_DET_FILL_HOLES && bw >= 3 && bh >= 3 && raw.area < (uint32_t)(bw*bh)) {
            timing_next(clock, DET_TIME_FILL);
            measured = fill_enclosed(&box);
            timing_next(clock, DET_TIME_AREA);
        }
        if (measured.area > DART_DET_AREA_MAX) { reason = DET_REJ_FILL_MAX; goto candidate_done; }
        /* 无孔的稀疏长链不能因为绕过破坏性中值而变成大目标。 */
        if (raw.area >= DART_DET_AREA_MIN && support < DART_DET_SMALL_AREA_MIN &&
            measured.area == raw.area) { reason = DET_REJ_SPARSE; goto candidate_done; }
        timing_next(clock, DET_TIME_SCORE);
        reason = DET_DIAG_HIT;
        out->found = 1;
        out->source = weak ? DET_WEAK : DET_SUPPORTED;
        out->green_area_px = (uint16_t)raw.area;
        out->peak_r = peak.r; out->peak_g = peak.g; out->peak_b = peak.b;
        out->center_x_q16 = (int32_t)((measured.sx << 16) / measured.area);
        out->center_y_q16 = (int32_t)((measured.sy << 16) / measured.area);
        out->box_x = bx; out->box_y = by; out->box_w = bw; out->box_h = bh;
        out->area_q8 = (int32_t)(measured.area * 256u);
        out->score_x10000 = (int32_t)(raw.area * 10000u);
        /* 以测量质心为圆心覆盖包围盒，不再执行轮廓追踪。 */
        int cx = out->center_x_q16 >> 16, cy = out->center_y_q16 >> 16;
        int dx = cx - bx > bx + bw - 1 - cx ? cx - bx : bx + bw - 1 - cx;
        int dy = cy - by > by + bh - 1 - cy ? cy - by : by + bh - 1 - cy;
        out->radius = (int)sqrtf((float)(dx * dx + dy * dy)) + 4;
candidate_done:
        if (diag) {
            diag->components++;
            diag->green_px += raw.area;
            if (reason < DET_REJ_COUNT && diag->rejected[reason] < UINT8_MAX)
                diag->rejected[reason]++;
            /* 命中跟随实际胜者；未命中保留原始绿色最多的拒绝域，同面积取先到者。
             * 不把排名靠后的合格域算作拒绝，也不把拒绝域写进 dart_detection。 */
            if (reason == DET_DIAG_HIT || (!out->found && raw.area > diag->raw_px)) {
                diag->reason = (uint8_t)reason;
                diag->box_x = (uint16_t)bx; diag->box_y = (uint8_t)by;
                diag->box_w = (uint16_t)bw; diag->box_h = (uint8_t)bh;
                diag->raw_px = raw.area; diag->measured_px = measured.area;
                diag->support = (uint8_t)support; diag->peak_g = peak.g;
                diag->snr_status = (uint8_t)snr; selected = stats;
            }
        }
        /* 还原框内其余未处理候选，只清掉本次临时位。 */
        for (int yy = by; yy < box.y1; ++yy) for (int xx = bx; xx < box.x1; ++xx)
            green_mask[yy*W+xx] &= RAW_GREEN;
        timing_next(clock, DET_TIME_SCAN);
    }
    if (diag && selected.n) {
        diag->bg_mean = (uint8_t)((selected.sum + selected.n / 2) / selected.n);
        diag->bg_sigma = (uint8_t)(sqrtf((float)selected.variance_n2) / selected.n + 0.5f);
    }
}

/* 仅在短时失检时读取上一实测位置周围33×33的原始Y，不扫描第二遍全图。
 * 高亮不等于绿色或过曝；这里只提供与视频对照的亮度证据。 */
static uint16_t nearby_bright_pixels(const uint8_t *frame)
{
    int cx = last_hit.x_q16 >> 16, cy = last_hit.y_q16 >> 16;
    uint16_t count = 0;
    for (int y = cy > 16 ? cy - 16 : 0; y <= cy + 16 && y < H; ++y)
        for (int x = cx > 16 ? cx - 16 : 0; x <= cx + 16 && x < W; ++x)
            count += frame[(y * W + x) * 2] >= 245;
    return count;
}

int green_detect(const uint8_t *frame, dart_detection *out)
{
    return green_detect_profiled(frame, out, NULL, NULL);
}
int green_detect_profiled(const uint8_t *frame, dart_detection *out,
                          dart_detection_timing *timing, uint32_t (*now_us)(void))
{
    if (timing) memset(timing, 0, sizeof(*timing));
    if (!frame || !out || (timing && !now_us)) return -1;
    detection_clock clock = {timing, now_us, timing ? now_us() : 0, DET_TIME_INIT};
    detection_region roi = next_region;
    int local = !region_is_full(&roi);
    det_eval_frames++;
    if (timing) {
        timing->search_x = (uint16_t)roi.x0; timing->search_y = (uint16_t)roi.y0;
        timing->search_w = (uint16_t)(roi.x1 - roi.x0); timing->search_h = (uint16_t)(roi.y1 - roi.y0);
        timing->search_mode = local ? DET_SEARCH_ROI : DET_SEARCH_FULL;
    }
    detect_region(frame, out, &roi, &clock);
    if (local && (!out->found || box_touches_inner_edge(out, &roi))) {
        /* 目标丢失或局部结果可能被裁断，当帧重新完整搜索；仅计一次帧数。 */
        unsigned roi_reason = out->found ? DET_DIAG_EDGE : (timing ? timing->diag.reason : DET_DIAG_EMPTY);
        if (timing) timing->search_mode = DET_SEARCH_FALLBACK;
        detect_region(frame, out, &full_region, &clock);
        if (timing) timing->diag.roi_reason = (uint8_t)roi_reason;
    }
    if (timing && !out->found && last_hit.valid)
        timing->diag.bright_px = nearby_bright_pixels(frame);
    next_region = out->found ? expand_box(out) : full_region;
    if (out->found) {
        last_hit.x_q16 = out->center_x_q16;
        last_hit.y_q16 = out->center_y_q16;
        last_hit.valid = 1;
        last_hit.misses = 0;
        det_found_frames++;
    } else if (last_hit.valid && ++last_hit.misses > DART_DET_KEEP_MISSES) {
        last_hit.valid = 0;
    }
    timing_next(&clock, DET_TIME_SCAN);
    return 0;
}
