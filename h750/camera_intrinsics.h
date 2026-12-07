#ifndef DART_CAMERA_INTRINSICS_H
#define DART_CAMERA_INTRINSICS_H

/* 320x240 相机内参标定结果（2026-12-02，584 视图，平均重投影误差 0.13 px）。
 * 用于像素→视线角换算，以及绘图时定位光心。 */

#define DART_CAM_FX 301.2147f
#define DART_CAM_FY 301.4772f
#define DART_CAM_CX 168.5940f
#define DART_CAM_CY 120.8661f

/* 畸变系数（OpenCV plumb_bob：k1,k2,p1,p2,k3），k3=0。 */
#define DART_CAM_K1 0.0040497f
#define DART_CAM_K2 -0.0869661f
#define DART_CAM_P1 -0.0016387f
#define DART_CAM_P2 0.0002503f

/* 绘图用的整数光心（四舍五入到像素）。 */
#define DART_CAM_CX_I 169
#define DART_CAM_CY_I 121

/* 安装方向与视频方向：
 *   DART_CAM_MOUNT_180   相机相对镖体倒装 180°（物理事实）
 *   DART_VIDEO_ROTATE_180 固件把每帧旋转 180° 后再检测/标注/编码，
 *                         这样坐标、标注和存盘视频都处于正置方向。
 * 两者同时为 1 时，vision_los.h 里的符号翻转会自动关闭（避免双重修正）。 */
#define DART_CAM_MOUNT_180 1
#define DART_VIDEO_ROTATE_180 1

#endif
