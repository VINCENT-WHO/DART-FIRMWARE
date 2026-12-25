#ifndef DART_GUIDANCE_H
#define DART_GUIDANCE_H

#include <stdint.h>

/* 导引模块（H750，50 Hz）：
 *   1) 相机给出视线角（已做倒置/安装修正）；
 *   2) 视线角经卡尔曼滤波（低通已旁路）；
 *   3) 追踪法：ω_ref = Kq · q；
 *   4) 打包成 0.1 °/s 的 int16，经 DART_GUIDE 下发 F103；
 *   5) F103 用陀螺闭环（1 kHz）→ 力矩 → B⁺ → 四路舵偏。
 * 面积反算距离仍保留（卡尔曼输出 range/vc），供后续装甲板偏置使用。
 * 只在触发后 GUIDE_START_US 之后才输出，之前返回 0（保持滚转环）。
 */

#define GUIDE_START_US      800000u    /* 触发后 0.8 s 接管（滚转收敛更充分） */
#define GUIDE_VISION_LEAD_US 100000u   /* 自动录像：识别与两套视觉滤波提前 0.1 s 启动 */
#define GUIDE_TIMEOUT_US    100000u    /* 上位机 100 ms 没收到新指令就退出 */

/* 导引律：追踪法 ω_ref = Kq · q。
 * 比例导引（PN）已于 2026-12-10 移除，需要对比时从提交 734da87 取回。 */
#define GUIDE_KQ            8.0f       /* 外环增益 /s（τ≈95ms，相位裕度约 45°） */
#define GUIDE_LOS_LP_MS     0.0f       /* 0=旁路低通，只用卡尔曼（避免串联滞后） */
#define GUIDE_LOS_Q_ACC     10.0f      /* 视线角过程加速度噪声谱密度 rad²/s³（滞后约 20~30 ms） */
#define GUIDE_LOS_R         1e-4f      /* 视线角观测噪声方差 rad²（约 0.6°，可按静止实测微调） */
#define GUIDE_LOST_HOLD_MS  300.0f     /* 丢目标后保持上一帧指令的时长 ms */
#define GUIDE_W_MAX_DPS     200.0f     /* 角速度指令限幅 °/s */

/* 距离标定：A = K_A · r^(-P_R)  →  r = (K_A / A)^(1/P_R) */
#define GUIDE_K_A           339.2f
#define GUIDE_P_R           1.989f
#define GUIDE_RANGE_Q_ACC   4.0f       /* 距离过程加速度噪声谱密度 m²/s³ */
#define GUIDE_RANGE_R       (0.25f * 0.25f)
#define GUIDE_AREA_MIN      4.0f       /* 小于这个面积认为距离无效 */
#define GUIDE_AREA_MAX      400.0f
#define GUIDE_RANGE_MIN     1.0f
#define GUIDE_RANGE_MAX     9.0f

/* 相机光轴相对镖体轴的俯仰安装角（光轴朝下为正，单位度）。
 * 当前保留 2026-12-12 设定值 10.0°，尚未用实拍/飞行数据标定，实测后按需调整。 */
#define GUIDE_CAM_TILT_DEG  10.0f



typedef struct {
    /* 输入 */
    int     found;          /* 本帧是否检出 */
    float   yaw_deg;        /* 视线偏航（右正） */
    float   pitch_deg;      /* 视线俯仰（上正） */
    float   area_px2;       /* 目标面积 */
    float   gyro_y_dps;     /* 俯仰角速度 */
    float   gyro_z_dps;     /* 偏航角速度 */
    float   acc_x_mps2;     /* 轴向加速度（用于估速） */
    uint32_t dt_us;         /* 距上一帧的时间 */
    uint32_t since_trigger_us;
    /* 输出：俯仰/偏航角速度指令（0.1 °/s），内环在 F103 上以 1 kHz 执行 */
    int     active;         /* 有消息要发，包括释放导引 */
    int     release;        /* 仅保留滚转，与正常跟踪时的零速区分 */
    int16_t w10[2];         /* [0]=绕 Y（抬头正），[1]=绕 Z（左转正） */
    /* 调试量 */
    float   range_m, vc_mps;                /* 距离卡尔曼输出（暂未参与控制） */
    float   los_rate_yaw, los_rate_pitch;   /* rad/s */
    float   w_ref_yaw, w_ref_pitch;         /* °/s */
} guide_state;

/* 相对触发确认的帧完成时间，不是主循环取帧时间，也不判定弹道最高点。
 * 手动录像立即识别；调小接管延时不能使无符号减法下溢。 */
static inline uint32_t guide_vision_start_us(unsigned automatic)
{
    return automatic && GUIDE_START_US > GUIDE_VISION_LEAD_US
        ? GUIDE_START_US - GUIDE_VISION_LEAD_US : 0u;
}

/* 每次打开录像窗口时单独授权，手动录像不继承上次自动触发状态。 */
static inline int guide_session_enabled(unsigned automatic, unsigned auto_fired, unsigned recording)
{
    return automatic && auto_fired && recording;
}

void guide_reset(guide_state *g);
int  guide_step(guide_state *g);

#endif
