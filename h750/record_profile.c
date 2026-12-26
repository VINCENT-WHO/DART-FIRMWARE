#include "record_profile.h"
#include <stddef.h>
#include <string.h>
#include <stdio.h>

const char record_profile_csv_header[] = "\xEF\xBB\xBF"
    "处理序号,AVI帧号_从0开始,帧完成相对触发_us,排队_us,图像处理_us,绘图_us,"
    "JPEG编码_us,保存_us,处理总计_us,帧完成至保存_us,相机累计丢帧,结果码,RAM追加_cycles,"
    "识别初始化_us,RGB绿色二值化_us,绿色中值_us,扫描及收尾_us,"
    "绿色连通域_us,面积筛选_us,最大目标选择_us,"
    "初始搜索X_px,初始搜索Y_px,初始搜索宽_px,初始搜索高_px,搜索模式_0全图1局部2回退,EKF估计_us,封闭填孔_us,"
    "代表域结果,局部回退原因,搜索绿点_px,连通域数,代表X_px,代表Y_px,代表宽_px,代表高_px,"
    "代表原绿_px,代表测量_px,中值支持_px,SNR判定,弱峰G,背景G均值,背景G标准差,上次命中附近Y245_px,"
    "拒绝过小,拒绝原绿过大,拒绝长条,拒绝信噪比,拒绝跳点,拒绝填孔超限,拒绝稀疏\r\n";

_Static_assert(sizeof(dart_detection_diag) <= 36, "check diagnostic RAM budget for 600 rows");

static const char *decision(unsigned reason)
{
    switch (reason) {
    case DET_DIAG_HIT: return "HIT";
    case DET_DIAG_EMPTY: return "NO_GREEN";
    case DET_DIAG_EDGE: return "EDGE";
    case DET_REJ_TINY: return "TINY";
    case DET_REJ_RAW_MAX: return "RAW_MAX";
    case DET_REJ_ASPECT: return "ASPECT";
    case DET_REJ_SNR: return "SNR";
    case DET_REJ_JUMP: return "JUMP";
    case DET_REJ_FILL_MAX: return "FILL_MAX";
    case DET_REJ_SPARSE: return "SPARSE";
    default: return "UNKNOWN";
    }
}

static const char *snr_decision(unsigned status)
{
    switch (status) {
    case DET_SNR_OFF: return "OFF";
    case DET_SNR_PASS: return "PASS";
    case DET_SNR_NO_SAMPLE: return "NO_SAMPLE";
    case DET_SNR_CONTRAST: return "CONTRAST";
    case DET_SNR_NOISE: return "NOISE";
    default: return "UNKNOWN";
    }
}

const char *const record_profile_detection_names[DET_TIME_COUNT] = {
    "识别初始化", "RGB绿色二值化", "绿色中值", "扫描及收尾",
    "绿色连通域", "面积筛选", "最大目标选择", "封闭填孔"
};

void record_profile_reset(record_profile *profile)
{
    /* 不清空整张表，减少准备时间；stored以内的行在使用前都会重新写入。 */
    memset(profile, 0, offsetof(record_profile, rows));
}

uint32_t record_profile_append(record_profile *profile, const record_profile_row *row)
{
    profile->attempts++;
    if (row->result < PROFILE_RESULT_COUNT) profile->result_count[row->result]++;
    for (unsigned i = 0; i < RECORD_PROFILE_STAGES; ++i) {
        profile->stage_sum[i] += row->stage_us[i];
        if (row->stage_us[i] > profile->stage_max[i]) profile->stage_max[i] = row->stage_us[i];
    }
    for (unsigned i = 0; i < DET_TIME_COUNT; ++i) {
        profile->detection_sum[i] += row->detection.stage_us[i];
        if (row->detection.stage_us[i] > profile->detection_max[i])
            profile->detection_max[i] = row->detection.stage_us[i];
    }
    profile->queue_sum += row->queue_us;
    profile->total_sum += row->total_us;
    if (row->queue_us > profile->queue_max) profile->queue_max = row->queue_us;
    if (row->total_us > profile->total_max) profile->total_max = row->total_us;
    if (profile->stored >= RECORD_PROFILE_CAPACITY) {
        profile->dropped_rows++;
        return UINT32_MAX;
    }
    uint32_t slot = profile->stored++;
    profile->rows[slot] = *row;
    return slot;
}

void record_profile_note_cycles(record_profile *profile, uint32_t slot, uint32_t cycles)
{
    profile->append_cycle_sum += cycles;
    if (cycles > profile->append_cycle_max) profile->append_cycle_max = cycles;
    if (slot < profile->stored) profile->rows[slot].append_cycles = cycles;
}

int record_profile_csv_line(char *buffer, size_t capacity, uint32_t attempt,
                            const record_profile_row *row)
{
    /* 失败但未入AVI的帧留空帧号，防止把UINT32_MAX误认为真实帧号。 */
    char index[16] = "";
    if (row->avi_index != UINT32_MAX)
        snprintf(index, sizeof(index), "%lu", (unsigned long)row->avi_index);
    const dart_detection_diag *d = &row->detection.diag;
    int skipped = row->detection.search_mode == DET_SEARCH_SKIPPED;
    int error = row->result == PROFILE_PROCESS_ERROR;
    char bright[6] = "";
    if (!skipped && !error && d->bright_px != UINT16_MAX)
        snprintf(bright, sizeof(bright), "%u", (unsigned)d->bright_px);
    return snprintf(buffer, capacity,
        "%lu,%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,"
        "%lu,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%lu,%lu,%lu,"
        "%s,%s,%lu,%u,%u,%u,%u,%u,%lu,%lu,%u,%s,%u,%u,%u,%s,%u,%u,%u,%u,%u,%u,%u\r\n",
        (unsigned long)attempt, index, (unsigned long)row->capture_us,
        (unsigned long)row->queue_us,
        (unsigned long)row->stage_us[0], (unsigned long)row->stage_us[1],
        (unsigned long)row->stage_us[2], (unsigned long)row->stage_us[3],
        (unsigned long)row->total_us, (unsigned long)(row->queue_us + row->total_us),
        (unsigned long)row->camera_drops, (unsigned long)row->result,
        (unsigned long)row->append_cycles,
        (unsigned long)row->detection.stage_us[DET_TIME_INIT],
        (unsigned long)row->detection.stage_us[DET_TIME_MASKS],
        (unsigned long)row->detection.stage_us[DET_TIME_MEDIAN_GREEN],
        (unsigned long)row->detection.stage_us[DET_TIME_SCAN],
        (unsigned long)row->detection.stage_us[DET_TIME_FLOOD],
        (unsigned long)row->detection.stage_us[DET_TIME_AREA],
        (unsigned long)row->detection.stage_us[DET_TIME_SCORE],
        (unsigned)row->detection.search_x, (unsigned)row->detection.search_y,
        (unsigned)row->detection.search_w, (unsigned)row->detection.search_h,
        (unsigned long)row->detection.search_mode,(unsigned long)row->filter_us,
        (unsigned long)row->detection.stage_us[DET_TIME_FILL],
        skipped ? "SKIP" : error ? "ERROR" : decision(d->reason),
        row->detection.search_mode == DET_SEARCH_FALLBACK ? decision(d->roi_reason) : "",
        (unsigned long)d->green_px, (unsigned)d->components,
        (unsigned)d->box_x, (unsigned)d->box_y, (unsigned)d->box_w, (unsigned)d->box_h,
        (unsigned long)d->raw_px, (unsigned long)d->measured_px, (unsigned)d->support,
        snr_decision(d->snr_status), (unsigned)d->peak_g, (unsigned)d->bg_mean,
        (unsigned)d->bg_sigma, bright, (unsigned)d->rejected[DET_REJ_TINY],
        (unsigned)d->rejected[DET_REJ_RAW_MAX], (unsigned)d->rejected[DET_REJ_ASPECT],
        (unsigned)d->rejected[DET_REJ_SNR], (unsigned)d->rejected[DET_REJ_JUMP],
        (unsigned)d->rejected[DET_REJ_FILL_MAX], (unsigned)d->rejected[DET_REJ_SPARSE]);
}
