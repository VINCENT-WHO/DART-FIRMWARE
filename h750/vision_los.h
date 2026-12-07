#ifndef DART_VISION_LOS_H
#define DART_VISION_LOS_H

#include "camera_intrinsics.h"
#include <math.h>

/* 相机相对镖体的安装滚转：0 = 正装，1 = 倒置 180°。
 * 倒置时图像的 +u（向右）对应机体左侧、+v（向下）对应机体上方，
 * 所以"右偏为正、上偏为正"的视线角要整体取反。
 * 若固件已把整帧旋转成正置（DART_VIDEO_ROTATE_180=1），坐标本身就是正的，
 * 这里就不再翻转，避免重复修正。 */
#define DART_VISION_ROLL_180 (DART_CAM_MOUNT_180 && !DART_VIDEO_ROTATE_180)

/* 由像素坐标计算视线角，单位度；yaw 右偏为正，pitch 上偏为正。
 * 这里只做相机→视线方向的换算，不含相机光轴相对镖体轴的俯仰安装角，
 * 该固定夹角在制导环节单独扣除。 */
static inline void dart_los_deg(int u, int v, float *yaw_deg, float *pitch_deg)
{
    float xn = ((float)u - DART_CAM_CX) / DART_CAM_FX;
    float yn = ((float)v - DART_CAM_CY) / DART_CAM_FY;
    float ay = atanf(xn) * 57.2957795f;
    float ap = atanf(yn) * 57.2957795f;
#if DART_VISION_ROLL_180
    *yaw_deg = -ay;    /* 图像向右 = 机体向左 */
    *pitch_deg = ap;   /* 图像向下 = 机体向上 */
#else
    *yaw_deg = ay;
    *pitch_deg = -ap;
#endif
}

#endif
