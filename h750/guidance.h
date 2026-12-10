#ifndef DART_GUIDANCE_H
#define DART_GUIDANCE_H

#include <stdint.h>

/* 比例导引（PN）终端段：
 *   1) 相机给出视线角（已做倒置/安装修正）；
 *   2) 目标面积反算距离，卡尔曼滤波得到距离和接近速度；
 *   3) 视线角卡尔曼滤波得到视线角速率 λ̇；
 *   4) PN：a = N · Vc · λ̇；
 *   5) 外环 P：ω_ref = a / V（把角加速度指令换成需要的转弯角速度）；
 *   6) 内环 P：δ = K·(ω_ref − ω)（用陀螺实测角速度）；
 *   7) 混控：把俯仰/偏航舵偏分到四片舵。
 *
 * 只在"起飞后 GUIDE_START_US"之后才输出，之前返回 0（保持原滚转环）。
 */

#define GUIDE_START_US      800000u    /* 触发后 0.8 s 接管（滚转收敛更充分） */
/* 录制结束后是否重启相机继续导引：台架用，飞行用不到，默认关闭。
 * 打开后 DONE 状态下会重新 camera_start()，实测有概率把主循环卡死。 */
#define GUIDE_AFTER_DONE    0
#define GUIDE_TIMEOUT_US    100000u    /* 上位机 100 ms 没收到新指令就退出 */

/* 导航比、内环增益、限幅 */
#define GUIDE_N             3.0f       /* 导航比 N */
/* 导引律选择：0=比例导引（PN，飞行用），1=追踪法（指向目标，台架验证用）。
 * 追踪法指令只与视线角成正比，灯静止偏在一侧也会持续出舵。 */
#define GUIDE_LAW_PURSUIT   1
#define GUIDE_KQ            8.0f       /* 追踪法外环增益，理论最大（τ≈95ms，PM≈45°） */
#define GUIDE_LOS_LP_MS     0.0f       /* 0=旁路低通，只用卡尔曼（避免串联滞后） */
#define GUIDE_LOST_HOLD_MS  300.0f     /* 丢目标后保持上一帧指令的时长 ms */
/* 台架辅助（飞行时保持 0）：
 * GUIDE_BENCH_VC>0 用固定接近速度替代估计值；GUIDE_POINT_K>0 叠加指向项。 */
#define GUIDE_BENCH_VC      0.0f
#define GUIDE_POINT_K       0.0f
#define GUIDE_ACC_MAX       80.0f      /* 侧向加速度指令限幅 m/s² */
#define GUIDE_W_MAX_DPS     200.0f     /* 角速度指令限幅 °/s */

/* 距离标定：A = K_A · r^(-P_R)  →  r = (K_A / A)^(1/P_R) */
#define GUIDE_K_A           339.2f
#define GUIDE_P_R           1.989f
#define GUIDE_AREA_MIN      4.0f       /* 小于这个面积认为距离无效 */
#define GUIDE_AREA_MAX      400.0f
#define GUIDE_RANGE_MIN     1.0f
#define GUIDE_RANGE_MAX     9.0f

/* 相机光轴相对镖体轴的俯仰安装角（光轴朝下为正，单位度）。
 * 目前未标定，先取 0；装好后实测再改。 */
#define GUIDE_CAM_TILT_DEG  0.0f

/* 轴向加速度积分估计速度的初值与上下限（m/s） */
#define GUIDE_V0            10.0f
#define GUIDE_V_MIN         4.0f
#define GUIDE_V_MAX         20.0f

/* 正负号约定（实测反了就取 -1；内环在 F103 上，符号在那里改） */
#define GUIDE_SIGN_YAW      1
#define GUIDE_SIGN_PITCH    1

#define GUIDE_US_PER_DEG    15.0f
#define GUIDE_US_MAX        225.0f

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
    int     active;
    int16_t w10[2];         /* [0]=绕 Y（抬头正），[1]=绕 Z（左转正） */
    /* 调试量 */
    float   range_m, vc_mps, speed_mps;
    float   los_rate_yaw, los_rate_pitch;   /* rad/s */
    float   a_yaw, a_pitch;                 /* m/s² */
    float   w_ref_yaw, w_ref_pitch;         /* °/s */
} guide_state;

void guide_reset(guide_state *g);
int  guide_step(guide_state *g);

#endif
