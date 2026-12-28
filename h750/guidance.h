#ifndef DART_GUIDANCE_H
#define DART_GUIDANCE_H

#include <stdint.h>

/* 导引模块（H750，50 Hz 视觉速率）：
 *   - 偏航通道（默认方案 B：PN-Rate 直接角速率 + 陀螺阻尼，去 ay_R 过载反馈）：
 *       1) 由 H750 1 kHz 姿态环形缓存按 (frame_us - GUIDE_CAM_EXP_LEAD_US) 反查曝光对齐姿态，
 *          结合 10° 相机下倾角投影得到水平惯性视线角 λ(t_k)（右正）；
 *       2) 变步长二状态卡尔曼观测器（[λ, λ̇]，连续白噪声加速度模型，自 0.70 s 视觉启动起预热，
 *          按真实有效帧间隔 dt_v 传播协方差，在 20/40/60 ms 丢帧下保持带宽与滞后稳定）
 *          输出平滑惯性视线角速率 λ̇_hat，带自适应残差野值门限、长丢帧衰减与末段冻结；
 *       3) 方案 B PN-Rate：r_cmd = clamp(N_rate · λ̇_hat, ±r_max)（右正），取反为左正 w10[1] 经
 *          DART_GUIDE 下发至 F103，由 F103 1 kHz 纯 (r_cmd − r) 角速率闭环阻尼执行（无 ay_R 环）。
 *   - 俯仰通道：保留两状态卡尔曼 + 比例追踪 ω_ref_pitch = Kq · q_pitch，经同一报文下发。
 *   - 若将 GUIDE_YAW_MODE 设为 1，则偏航切换为方案 A 过载 PN（DART_GUIDE_PN）；设为 0 回退原追踪法。
 *   - 只在触发后 GUIDE_START_US 之后才输出，之前返回 0（保持滚转环）。
 */

#define GUIDE_START_US      800000u    /* 触发后 0.8 s 接管偏航（滚转收敛更充分） */
#define GUIDE_PITCH_START_US 1300000u  /* 触发后 1.3 s 接管俯仰 PN-Rate（0.70 s 起同步预热 KF2，之前俯仰零输出） */
#define GUIDE_VISION_LEAD_US 100000u   /* 自动录像：识别与视觉滤波提前 0.1 s 启动（0.70 s 预热） */
#define GUIDE_SD_QUIET_US   1900000u   /* 自动飞行前 1.90 s 静默写卡（全程 RAM 缓冲、跳 JPEG/AVI），零阻塞保障 50 Hz 导引 */
#define GUIDE_TIMEOUT_US    100000u    /* 上位机 100 ms 没收到新指令就退出 */

/* 偏航导引模式：0=原比例追踪（DART_GUIDE）；1=方案 A 过载 PN（DART_GUIDE_PN）；2=方案 B 视线角速率 PN-Rate（DART_GUIDE） */
#define GUIDE_YAW_MODE           2

/* 方案 B 偏航 & 俯仰 PN-Rate 参数（直接角速率指令，去 ay_R 过载反馈环） */
#define GUIDE_PN_RATE_N          12.0f     /* 偏航视线角速率 -> 偏航角速率比例系数 N_rate */
#define GUIDE_PN_RATE_MAX_DPS    280.0f    /* 偏航角速率指令限幅 r_max（°/s） */
#define GUIDE_PN_PITCH_RATE_N    10.0f     /* 俯仰视线角速率 -> 俯仰角速率比例系数 N_rate_pitch（重力曲率补偿 APN） */
#define GUIDE_PN_PITCH_RATE_MAX_DPS 240.0f /* 俯仰角速率指令限幅 q_max（°/s） */
#define GUIDE_PN_PITCH_V0_MPS    13.5f     /* 末段空速基准（m/s，REC00089 实测 13.43 m/s），用于重力曲率补偿 λ̇_g = g·cos(el)/(2·V0) */

/* 方案 A 偏航 PN 参数（保留兼容 GUIDE_YAW_MODE=1，共用敏捷档 KF2 参数） */
#define GUIDE_PN_N               3.5f      /* 有效过载导航比 N' */
#define GUIDE_PN_V0_MPS          18.0f     /* 巡航等效水平速度 V0（m/s） */
#define GUIDE_PN_AY_MAX_MPS2     3.5f      /* 偏航过载指令限幅（m/s²） */
#define GUIDE_PN_KF_Q_ACC        1000.0f   /* 惯性视线角过程加速度噪声谱密度（deg²/s³，敏捷档 Q/R=25000 s⁻³，50Hz fn≈5.3Hz） */
#define GUIDE_PN_KF_R_DEG2       0.04f     /* 惯性视线角观测噪声方差（deg²，对应 σ=0.20°） */
#define GUIDE_PN_KF_INIT_P11     400.0f    /* 初始视线角速率方差（(deg/s)²，对应 20 °/s） */
#define GUIDE_PN_INIT_LD_MAX_DPS 40.0f     /* 第 2 帧初始化视线角速率限幅（°/s） */
#define GUIDE_PN_LD_MAX_DPS      150.0f    /* 运行期视线角速率估计限幅（°/s） */
#define GUIDE_PN_RES_GATE_DEG    6.0f      /* 观测残差野值门限下限（°，与 3√S 取较大值） */
#define GUIDE_PN_REJECT_RESET    3u        /* 连续拒收帧数达到后重置观测器 */
#define GUIDE_PN_DECAY_START_US  150000u   /* 连续丢帧超过 150 ms 后加速衰减归零（短丢帧保持不衰减） */
#define GUIDE_PN_DECAY_FAST      0.65f     /* 长丢帧（>150 ms）每帧衰减系数 */
#define GUIDE_PN_FREEZE_US       1600000u  /* 末段冻结时刻（相对触发 1.60 s，撞击前约 60 ms） */
#define GUIDE_PN_FREEZE_AREA_PX2 130.0f    /* 末段近距面积冻结阈值（px²，对应距撞击约 55~60 ms） */
#define GUIDE_CAM_EXP_LEAD_US    10000u    /* 曝光中心相对帧完成时刻的提前量（µs，默认 10 ms） */

/* 俯仰追踪法（及回退模式）外环参数 */
#define GUIDE_KQ            12.0f      /* 俯仰追踪外环增益 /s（回退模式时也用于偏航） */
#define GUIDE_LOS_LP_MS     0.0f       /* 0=旁路低通，只用卡尔曼（避免串联滞后） */
#define GUIDE_LOS_Q_ACC     10.0f      /* 视线角过程加速度噪声谱密度 rad²/s³（滞后约 20~30 ms） */
#define GUIDE_LOS_R         1e-4f      /* 视线角观测噪声方差 rad²（约 0.6°，可按静止实测微调） */
#define GUIDE_LOST_HOLD_MS  300.0f     /* 丢目标后保持/衰减指令的最长时长 ms */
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

/* 相机光轴相对镖体轴的俯仰安装角（光轴朝下为正，单位度）。 */
#define GUIDE_CAM_TILT_DEG  10.0f

enum {
    GUIDE_AB_UNINIT  = 0,
    GUIDE_AB_INIT1   = 1,
    GUIDE_AB_RUNNING = 2,
    GUIDE_AB_FROZEN  = 3,
};

typedef struct {
    /* 输入 */
    int     found;              /* 本帧是否检出 */
    float   yaw_deg;            /* 相机视线偏航（右正，°） */
    float   pitch_deg;          /* 相机视线俯仰（上正，°） */
    float   area_px2;           /* 目标面积（px²） */
    float   gyro_y_dps;         /* 俯仰角速度（°/s） */
    float   gyro_z_dps;         /* 偏航角速度（°/s） */
    float   acc_x_mps2;         /* 轴向加速度（m/s²） */
    uint32_t dt_us;             /* 距上一帧的时间（µs） */
    uint32_t since_trigger_us;  /* 帧完成相对触发时刻（µs） */
    /* 时间对齐惯性视线输入（由 guide_attitude 投影给出；未置位时回退为 yaw_deg） */
    int     los_inertial_valid;
    float   head_right_deg;     /* 曝光对齐时刻水平机头航向（右正，°） */
    float   los_horiz_deg;      /* 时间对齐水平惯性视线方位 λ_meas（右正，°） */
    float   los_el_deg;         /* 时间对齐世界系惯性高低视线角 λ_el（上正，°） */

    /* 输出 */
    int     active;             /* 有消息要发，包括释放导引 */
    int     release;            /* 仅保留滚转，与正常跟踪时的零指令区分 */
    int     use_pn;             /* 1=发送 DART_GUIDE_PN，0=发送 DART_GUIDE */
    int16_t w10[2];             /* [0]=俯仰角速度(0.1°/s,抬头正)，[1]=偏航角速度(0.1°/s,左转正) */
    int16_t ay_cmd_mmps2;       /* 方案 A 偏航过载指令（mm/s²，右正） */

    /* 调试与日志量 */
    float   range_m, vc_mps;                /* 距离卡尔曼输出（暂未参与控制） */
    float   los_rate_yaw, los_rate_pitch;   /* rad/s（PN 模式下 los_rate_yaw 为 λ̇_hat） */
    float   w_ref_yaw, w_ref_pitch;         /* °/s */
    float   lam_meas_deg;                   /* 展开后的连续惯性视线角观测（°） */
    float   lam_hat_deg;                    /* 滤波惯性视线角 λ_hat（°） */
    float   lam_dot_hat_dps;                /* 估计视线角速率 λ̇_hat（°/s） */
    float   ay_cmd_mps2;                    /* 方案 A 偏航过载指令（m/s²，右正） */
    uint8_t ab_state;                       /* GUIDE_AB_*（日志兼容枚举） */
    uint8_t pn_frozen;                      /* 1=末段已冻结 λ̇_hat 更新 */
    uint8_t pn_rejected;                    /* 1=本帧观测被残差门限拒收 */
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

/* 自动飞行制导静默窗（0 ~ GUIDE_SD_QUIET_US）：禁止同步 SD 写盘与 JPEG 编码，优先保障 50 Hz 导引零阻塞。 */
static inline int guide_sd_quiet_active(unsigned automatic, unsigned auto_fired, unsigned recording,
                                        uint32_t now_us, uint32_t start_us)
{
    return guide_session_enabled(automatic, auto_fired, recording) &&
           (uint32_t)(now_us - start_us) < GUIDE_SD_QUIET_US;
}

void guide_reset(guide_state *g);
int  guide_step(guide_state *g);

#endif
