"""Declarative parameter schema and safe C-header parser/writer for DART firmware.

Single source of truth: reads directly from and writes back to the real C headers
while preserving original comments, formatting, and line endings.
"""

from __future__ import annotations

import difflib
import math
import re
from pathlib import Path
from typing import Any, Dict, List, Tuple

ROOT = Path(__file__).resolve().parents[1]

CATEGORIES = [
    {
        "id": "vision",
        "label": "视觉与触发",
        "subtitle": "H750 相机曝光、绿灯识别与发射触发",
        "chip": "h750",
        "groups": [
            {"id": "exposure", "title": "曝光与增益", "desc": "OV5640 手动快门与模拟增益（固定曝光避免画面拖影）"},
            {"id": "detector", "title": "绿灯识别阈值", "desc": "机载 RGB 颜色分割、面积门限与抗干扰过滤"},
            {"id": "trigger", "title": "画面方向与发射触发", "desc": "倒装旋转配置与 X 轴加速度自动录屏触发"},
        ],
    },
    {
        "id": "guidance",
        "label": "追踪与导引",
        "subtitle": "H750 方案 A 偏航 PN 观测器、俯仰追踪与视线滤波",
        "chip": "h750",
        "groups": [
            {"id": "pn_outer", "title": "方案 A 偏航 PN 与变步长 KF2 观测器", "desc": "时间对齐水平惯性视线角速率估计与真 PN 过载指令"},
            {"id": "kalman", "title": "视线角卡尔曼滤波（俯仰/回退）", "desc": "平滑视觉抖动并抑制滞后（右侧实时预览 10° 阶跃响应）"},
            {"id": "pursuit", "title": "接管时序与俯仰追踪律", "desc": "视觉预热/接管延时、俯仰比例追踪与丢目标策略"},
        ],
    },
    {
        "id": "control",
        "label": "姿态与控制",
        "subtitle": "F103 1 kHz 方案 A 过载内环、导引速率环、滚转 PD 与中立点",
        "chip": "f103",
        "groups": [
            {"id": "pn_inner", "title": "方案 A 偏航过载反馈内环", "desc": "1 kHz 侧向加速度 15 Hz 低通反馈与陀螺阻尼"},
            {"id": "guide_inner", "title": "俯仰/回退角速度内环", "desc": "1 kHz 陀螺闭环与速度调度力矩分配"},
            {"id": "roll_pid", "title": "全程滚转角度 PD", "desc": "以触发姿态为 0°，跟踪、丢目标和导引断流期间持续稳滚"},
            {"id": "neutral", "title": "四路舵机中立点", "desc": "逐路机械零位微调（每 15 µs 约 1° 舵偏）"},
        ],
    },
]


# Each parameter maps cleanly between a human-friendly UI value and a C #define macro.
# Supported codecs:
#   - "int":   macro holds integer (optional suffix "u", parenthesized negative allowed)
#   - "float": macro holds float literal with "f" suffix
#   - "bool":  macro holds 0 or 1
# Optional "scale": raw_value = round(ui_value * scale) for int, or ui_value * scale for float
# (so ui_value = raw_value / scale).
PARAMETERS: List[Dict[str, Any]] = [
    # ────────────────────────── 视觉：曝光与增益 ──────────────────────────
    {
        "id": "DART_CAMERA_EXPOSURE_US",
        "file": "h750/camera_exposure.h",
        "macro": "DART_CAMERA_EXPOSURE_US",
        "chips": ["h750"],
        "category": "vision",
        "group": "exposure",
        "label": "固定快门曝光时间",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 200,
        "max": 10000,
        "step": 100,
        "fine_steps": [50, 100, 500],
        "decimals": 0,
        "default": 1600,
        "desc": "OV5640 手动曝光时间，固件按行周期（19.7 µs/行）四舍五入为整数行。",
        "effect": "调大 → 画面更亮、远处小灯更易检出，但高速运动拖影与背景过曝增加；调小 → 抗运动模糊与抗环境光更强。",
    },
    {
        "id": "DART_CAMERA_GAIN_RAW",
        "file": "h750/camera_exposure.h",
        "macro": "DART_CAMERA_GAIN_RAW",
        "chips": ["h750"],
        "category": "vision",
        "group": "exposure",
        "label": "相机模拟增益",
        "unit": "×",
        "codec": "int",
        "suffix": "u",
        "scale": 16,
        "min": 1.0,
        "max": 16.0,
        "step": 0.25,
        "fine_steps": [0.25, 0.5, 1.0],
        "decimals": 2,
        "default": 2.0,
        "desc": "OV5640 手动模拟增益（底层寄存器步进为 1/16 倍，2.0× 对应 32u）。",
        "effect": "调大 → 提高暗光与远距绿灯亮度，但画面底噪同步放大；调小 → 画面更干净，减少误检。",
    },
    # ────────────────────────── 视觉：绿灯识别阈值 ──────────────────────────
    {
        "id": "DART_DET_G_MIN",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_G_MIN",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "绿色通道亮度下限（G_MIN）",
        "unit": "",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 40,
        "max": 245,
        "step": 5,
        "fine_steps": [1, 5, 10],
        "decimals": 0,
        "default": 140,
        "desc": "RGB 空间中判定候选绿色像素的最小 G 分量（0~255）。",
        "effect": "调大 → 过滤暗绿色背景与杂光，但远距暗弱目标可能漏检；调小 → 灵敏度更高，易检出远距目标。",
    },
    {
        "id": "DART_DET_GREEN_EXCESS_MIN",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_GREEN_EXCESS_MIN",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "绿色纯度优势（G − (R+B)/2）",
        "unit": "",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 5,
        "max": 80,
        "step": 1,
        "fine_steps": [1, 2, 5],
        "decimals": 0,
        "default": 20,
        "desc": "绿色相对红/蓝均值的净优势门槛，用于剔除白光、灰墙和日光灯过曝区。",
        "effect": "调大 → 去白光与抗灯管干扰能力更强；调小 → 绿灯边缘发白时更容易保留完整面积。",
    },
    {
        "id": "DART_DET_AREA_MIN",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_AREA_MIN",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "绿色与中值支持门槛",
        "unit": "px",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 4,
        "max": 100,
        "step": 1,
        "fine_steps": [1, 2, 5],
        "decimals": 0,
        "default": 10,
        "desc": "原始绿色数和局部 3×3 中值支持点数均达到此值才免做弱点检查。补孔不参与判定。",
        "effect": "调大 → 减少零星绿点误检；调小 → 更早识别远距离小光斑。",
    },
    {
        "id": "DART_DET_SMALL_AREA_MIN",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_SMALL_AREA_MIN",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "小目标最小面积",
        "unit": "px",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1,
        "max": 20,
        "step": 1,
        "fine_steps": [1, 2],
        "decimals": 0,
        "default": 3,
        "desc": "原始绿色连通域的像素数下限，未达主门槛时还须通过信噪比和位置检查。",
        "effect": "调小 → 极远距离（15m+）更早锁定；调大 → 减少单像素噪点触发误锁。",
    },
    {
        "id": "DART_DET_SNR_K",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_SNR_K",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "小目标信噪比倍数（K·σ）",
        "unit": "σ",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 2,
        "max": 12,
        "step": 1,
        "fine_steps": [1, 2],
        "decimals": 0,
        "default": 5,
        "desc": "小面积目标峰值亮度必须高出局部环带背景至少 K 倍标准差才被采信。",
        "effect": "调大 → 小目标筛选更严格、抗误检；调小 → 更容易在杂乱背景下捞出小绿点。",
    },
    {
        "id": "DART_DET_SNR_DELTA",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_SNR_DELTA",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "小目标最小亮度差（ΔG）",
        "unit": "",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 10,
        "max": 80,
        "step": 5,
        "fine_steps": [1, 5, 10],
        "decimals": 0,
        "default": 25,
        "desc": "小面积候选峰值 G 与周围背景均值的最小绝对差值。",
        "effect": "调大 → 排除微弱反光；调小 → 暗光环境下更容易检出远距目标。",
    },
    {
        "id": "DART_DET_ASPECT_MAX",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_ASPECT_MAX",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "细长干扰排除长宽比",
        "unit": "×",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 10,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 4,
        "desc": "外接矩形长边/短边达到该倍数时判定为灯管等细长干扰并剔除（0 表示关闭）。",
        "effect": "调小（如 3）→ 更激进排除细长光条；调大或设 0 → 允许更扁的目标（如严重运动拖影）。",
    },
    {
        "id": "DART_DET_FILL_HOLES",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_FILL_HOLES",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "封闭轮廓填孔",
        "unit": "",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 1,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 1,
        "desc": "只填充原始绿色轮廓完全包围的区域，不向外吸收相邻白光。",
        "effect": "1：按完整光斑测量面积和质心；0：仅按原始绿色测量。测距时应与标定口径一致。",
    },
    # ────────────────────────── 视觉：画面与触发 ──────────────────────────
    {
        "id": "DART_CAM_MOUNT_180",
        "file": "h750/camera_intrinsics.h",
        "macro": "DART_CAM_MOUNT_180",
        "chips": ["h750"],
        "category": "vision",
        "group": "trigger",
        "label": "相机物理倒装 180°",
        "unit": "",
        "codec": "bool",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 1,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 1,
        "desc": "声明相机模组在结构上相对镖体是否倒置 180° 安装。",
        "effect": "须与实物装机方向严格一致，否则俯仰与偏航导引方向会全部反相。",
    },
    {
        "id": "DART_VIDEO_ROTATE_180",
        "file": "h750/camera_intrinsics.h",
        "macro": "DART_VIDEO_ROTATE_180",
        "chips": ["h750"],
        "category": "vision",
        "group": "trigger",
        "label": "机内整帧旋转 180° 正置",
        "unit": "",
        "codec": "bool",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 1,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 1,
        "desc": "开启后在检测/标注/存盘前先把整帧旋转成正立画面，并自动同步旋转光心坐标。",
        "effect": "开启后录像与检测坐标均为正置，更便于回放排查。",
    },
    {
        "id": "DART_AUTO_THRESHOLD_MG",
        "file": "common/auto_record.h",
        "macro": "DART_AUTO_THRESHOLD_MG",
        "chips": ["h750", "f103"],
        "category": "vision",
        "group": "trigger",
        "label": "发射触发加速度阈值（X 轴）",
        "unit": "g",
        "codec": "int",
        "suffix": "u",
        "scale": 1000,
        "min": 1.0,
        "max": 12.0,
        "step": 0.1,
        "fine_steps": [0.1, 0.5, 1.0],
        "decimals": 2,
        "default": 3.0,
        "desc": "机体长轴（X 轴）加速度绝对值连续超过该阈值时判定发射，触发录屏与滚转/导引计时。两板共用触发头文件，修改后同步 INFO 文案。",
        "effect": "调大 → 更不易因手持晃动误触发；调小 → 轻推/低初速发射也能可靠触发。",
    },
    {
        "id": "DART_AUTO_HOLD_US",
        "file": "common/auto_record.h",
        "macro": "DART_AUTO_HOLD_US",
        "chips": ["h750", "f103"],
        "category": "vision",
        "group": "trigger",
        "label": "触发持续确认时长",
        "unit": "ms",
        "codec": "int",
        "suffix": "u",
        "scale": 1000,
        "min": 5,
        "max": 100,
        "step": 5,
        "fine_steps": [1, 5, 10],
        "decimals": 0,
        "default": 20,
        "desc": "X 轴加速度必须连续保持超过阈值的最短时间，用来过滤瞬时磕碰毛刺。",
        "effect": "调大 → 抗误触更强但触发时刻略延后；调小 → 更快进入录制。",
    },
    {
        "id": "DART_AUTO_DURATION_US",
        "file": "common/auto_record.h",
        "macro": "DART_AUTO_DURATION_US",
        "chips": ["h750"],
        "category": "vision",
        "group": "trigger",
        "label": "单次自动记录时长",
        "unit": "s",
        "codec": "int",
        "suffix": "u",
        "scale": 1000000,
        "min": 3,
        "max": 20,
        "step": 1,
        "fine_steps": [1, 2],
        "decimals": 0,
        "default": 10,
        "desc": "发射触发后持续录像与保存 IMU 的总时间，结束后自动整理 CSV 并进入 DONE。",
        "effect": "调大 → 录得更久，但落地后整理保存耗时更长、占更多 TF 卡空间。",
    },
    # ────────────────────────── 追踪与导引：方案 A 偏航 PN ──────────────────────────
    {
        "id": "GUIDE_YAW_MODE",
        "file": "h750/guidance.h",
        "macro": "GUIDE_YAW_MODE",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "偏航导引模式（0追踪/1过载PN/2角速率PN）",
        "unit": "",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 2,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 2,
        "desc": "0=原比例追踪（DART_GUIDE）；1=方案 A 过载 PN（DART_GUIDE_PN）；2=方案 B 视线角速率 PN-Rate（DART_GUIDE，无 ay_R 环）。",
        "effect": "模式 2 保留 3D KF2 视线角速率估计，直接转换为偏航角速率指令交给 F103 纯陀螺闭环阻尼。",
    },
    {
        "id": "GUIDE_PN_RATE_N",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_RATE_N",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "PN-Rate 比例系数（N_rate）",
        "unit": "",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 1.0,
        "max": 8.0,
        "step": 0.1,
        "fine_steps": [0.1, 0.25, 0.5],
        "decimals": 2,
        "default": 6.75,
        "desc": "方案 B 偏航角速率指令系数：r_cmd = clamp(N_rate · λ̇_hat, ±r_max)（右正）。",
        "effect": "调大 → 对视线角速率响应更积极；过大易提前触发混控余量饱和。",
    },
    {
        "id": "GUIDE_PN_RATE_MAX_DPS",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_RATE_MAX_DPS",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "PN-Rate 偏航角速率限幅（r_max）",
        "unit": "°/s",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 40.0,
        "max": 250.0,
        "step": 5.0,
        "fine_steps": [5.0, 10.0, 20.0],
        "decimals": 0,
        "default": 240.0,
        "desc": "方案 B 外环下发给 F103 的偏航角速率指令绝对值上限。",
        "effect": "限制末段最大偏航角速率需求，与 F103 舵面混控限幅配合。",
    },
    {
        "id": "GUIDE_PN_N",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_N",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "PN 有效过载导航比（N'）",
        "unit": "",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 1.5,
        "max": 6.0,
        "step": 0.1,
        "fine_steps": [0.1, 0.25, 0.5],
        "decimals": 2,
        "default": 3.5,
        "desc": "真 PN 过载指令系数：ay_cmd = clamp(N' · V0 · λ̇_hat, ±ay_max)。",
        "effect": "调大 → 修正更积极；过大易放大视线角速率噪声并增加舵面抖动。",
    },
    {
        "id": "GUIDE_PN_V0_MPS",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_V0_MPS",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "PN 等效巡航速度（V0）",
        "unit": "m/s",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 10.0,
        "max": 30.0,
        "step": 0.5,
        "fine_steps": [0.5, 1.0, 2.0],
        "decimals": 1,
        "default": 18.0,
        "desc": "REC42/44/45 联合辨识的中末段等效水平巡航速度（18.0 m/s）。",
        "effect": "与 N' 共同决定从 λ̇_hat 到需用侧向过载的标度。",
    },
    {
        "id": "GUIDE_PN_AY_MAX_MPS2",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_AY_MAX_MPS2",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "偏航过载指令限幅（ay_max）",
        "unit": "m/s²",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 1.0,
        "max": 6.0,
        "step": 0.1,
        "fine_steps": [0.1, 0.25, 0.5],
        "decimals": 2,
        "default": 3.5,
        "desc": "方案 A 外环下发给 F103 的侧向过载指令绝对值上限。",
        "effect": "防止大侧滑角失速及舵面长时间打满饱和。",
    },
    {
        "id": "GUIDE_PN_KF_Q_ACC",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_KF_Q_ACC",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "PN 视线率 KF2 过程加速度噪声（Q）",
        "unit": "deg²/s³",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 50.0,
        "max": 10000.0,
        "step": 50.0,
        "fine_steps": [50.0, 100.0, 250.0],
        "decimals": 1,
        "default": 1000.0,
        "desc": "变步长二状态 KF 惯性视线角过程加速度噪声谱密度（敏捷档 1000，配 R=0.04 时 50 Hz 等效 fn ≈ 5.3 Hz、斜坡滞后 ~34 ms）。",
        "effect": "调大 → 末段加速视线率跟踪更快、滞后更小，但会略增速率白噪声；调小 → 更平滑但滞后增大。",
    },
    {
        "id": "GUIDE_PN_KF_R_DEG2",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_KF_R_DEG2",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "PN 视线率 KF2 观测噪声方差（R）",
        "unit": "deg²",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 0.005,
        "max": 1.0,
        "step": 0.005,
        "fine_steps": [0.005, 0.01, 0.02],
        "decimals": 3,
        "default": 0.04,
        "desc": "时间对齐水平惯性视线角观测噪声方差（0.04 deg² 对应 σ = 0.20°；带宽由 Q/R 比值决定）。",
        "effect": "调小 → 更信任最新视觉帧、响应更快；调大 → 滤波更平滑、抗视觉抖动更强。",
    },
    {
        "id": "GUIDE_PN_FREEZE_US",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_FREEZE_US",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "末段冻结时间门限",
        "unit": "s",
        "codec": "int",
        "suffix": "u",
        "scale": 1000000,
        "min": 1.2,
        "max": 2.5,
        "step": 0.02,
        "fine_steps": [0.01, 0.02, 0.05],
        "decimals": 2,
        "default": 1.60,
        "desc": "撞击前约 60 ms 冻结 λ̇_hat 更新，防止近距 1/R 发散与视差打满舵。",
        "effect": "结合近距面积阈值双保险，任一触发即锁存末段过载指令。",
    },
    {
        "id": "GUIDE_PN_FREEZE_AREA_PX2",
        "file": "h750/guidance.h",
        "macro": "GUIDE_PN_FREEZE_AREA_PX2",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "末段近距面积冻结阈值",
        "unit": "px²",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 60.0,
        "max": 400.0,
        "step": 10.0,
        "fine_steps": [5.0, 10.0, 20.0],
        "decimals": 0,
        "default": 130.0,
        "desc": "检出绿灯面积达到该阈值时即锁存末段冻结（REC42/44/45 撞击前约 55~60 ms 为 130~156 px²）。",
        "effect": "即使发射初速变化导致撞击时间提前，也能在撞击前 ~60 ms 自动冻结。",
    },
    {
        "id": "GUIDE_CAM_EXP_LEAD_US",
        "file": "h750/guidance.h",
        "macro": "GUIDE_CAM_EXP_LEAD_US",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pn_outer",
        "label": "姿态对齐曝光中心提前量",
        "unit": "ms",
        "codec": "int",
        "suffix": "u",
        "scale": 1000,
        "min": 0,
        "max": 25,
        "step": 1,
        "fine_steps": [1, 2, 5],
        "decimals": 0,
        "default": 10,
        "desc": "从帧完成时刻前推至曝光中心查 1 kHz 姿态环形缓存的提前量（默认 10 ms）。",
        "effect": "消除卷帘读出与图像处理延迟造成的寄生姿态回路。",
    },
    # ────────────────────────── 追踪与导引：卡尔曼滤波 ──────────────────────────
    {
        "id": "GUIDE_LOS_Q_ACC",
        "file": "h750/guidance.h",
        "macro": "GUIDE_LOS_Q_ACC",
        "chips": ["h750"],
        "category": "guidance",
        "group": "kalman",
        "label": "视线角过程噪声强度（Q_ACC）",
        "unit": "rad²/s³",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 0.1,
        "max": 60.0,
        "step": 0.5,
        "fine_steps": [0.2, 1.0, 5.0],
        "decimals": 2,
        "default": 10.0,
        "desc": "卡尔曼滤波的主旋钮：描述视线角突然加速变向的剧烈程度（离散白噪声加速度模型）。",
        "effect": "调大 → 滤波器更信相机最新画面，滞后显著减小、跟手更快；调小 → 输出更平滑，但快速转向时会拖尾滞后。",
    },
    {
        "id": "GUIDE_LOS_R",
        "file": "h750/guidance.h",
        "macro": "GUIDE_LOS_R",
        "chips": ["h750"],
        "category": "guidance",
        "group": "kalman",
        "label": "视线角观测噪声方差（R）",
        "unit": "×10⁻⁴ rad²",
        "codec": "float",
        "suffix": "f",
        "scale": 1e-4,
        "min": 0.1,
        "max": 10.0,
        "step": 0.1,
        "fine_steps": [0.05, 0.1, 0.5],
        "decimals": 2,
        "default": 1.0,
        "desc": "相机检测视线角的测量抖动方差（1.0 ×10⁻⁴ rad² 约对应 0.57° 静止抖动，建议按静止 DETECT.CSV 实测设定）。",
        "effect": "调大 → 认为相机更抖、滤波更平滑（滞后略增）；调小 → 更信任每帧视觉观测。",
    },
    {
        "id": "GUIDE_LOS_LP_MS",
        "file": "h750/guidance.h",
        "macro": "GUIDE_LOS_LP_MS",
        "chips": ["h750"],
        "category": "guidance",
        "group": "kalman",
        "label": "前置一阶低通时间常数",
        "unit": "ms",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 0.0,
        "max": 40.0,
        "step": 1.0,
        "fine_steps": [1.0, 2.0, 5.0],
        "decimals": 1,
        "default": 0.0,
        "desc": "位于卡尔曼之前的额外一阶低通滤波时间常数；0 表示旁路（推荐保持 0，避免串联引入额外滞后）。",
        "effect": "调大 → 叠加更强平滑但直接增加相位滞后；一般仅在禁用卡尔曼思路下使用。",
    },
    {
        "id": "GUIDE_RANGE_Q_ACC",
        "file": "h750/guidance.h",
        "macro": "GUIDE_RANGE_Q_ACC",
        "chips": ["h750"],
        "category": "guidance",
        "group": "kalman",
        "label": "距离估计过程噪声（预留）",
        "unit": "m²/s³",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 0.1,
        "max": 20.0,
        "step": 0.5,
        "fine_steps": [0.5, 1.0, 2.0],
        "decimals": 2,
        "default": 4.0,
        "desc": "面积反算距离卡尔曼的过程加速度噪声（当前仅记录，预留给后续装甲板偏置补偿使用）。",
        "effect": "调大 → 距离跟踪响应更快；调小 → 距离与接近速度曲线更平滑。",
    },
    # ────────────────────────── 追踪与导引：外环追踪律 ──────────────────────────
    {
        "id": "GUIDE_START_US",
        "file": "h750/guidance.h",
        "macro": "GUIDE_START_US",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pursuit",
        "label": "叠加导引延时",
        "unit": "s",
        "codec": "int",
        "suffix": "u",
        "scale": 1000000,
        "min": 0.1,
        "max": 3.0,
        "step": 0.05,
        "fine_steps": [0.05, 0.1, 0.2],
        "decimals": 2,
        "default": 0.8,
        "desc": "触发确认后允许下发导引指令的时间。自动录像的识别和视觉滤波提前 0.1 s 启动，最早从触发时开始；手动录像不延迟识别、不下发导引。",
        "effect": "调大可延长纯滚转阶段，调小可更早叠加俯仰和偏航。滚转全程保持。",
    },
    {
        "id": "GUIDE_KQ",
        "file": "h750/guidance.h",
        "macro": "GUIDE_KQ",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pursuit",
        "label": "追踪外环比例增益（Kq）",
        "unit": "/s",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 1.0,
        "max": 16.0,
        "step": 0.5,
        "fine_steps": [0.2, 0.5, 1.0],
        "decimals": 2,
        "default": 12.0,
        "desc": "追踪法外环增益：角速度指令 ω_ref = Kq · q（例如视线偏 5°、Kq=12 时指令幅值 60 °/s）。",
        "effect": "调大 → 对准目标更积极、修正更猛，但过大叠加视觉延迟会导致蛇形摆头；调小 → 弹道更柔和稳健。",
    },
    {
        "id": "GUIDE_W_MAX_DPS",
        "file": "h750/guidance.h",
        "macro": "GUIDE_W_MAX_DPS",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pursuit",
        "label": "角速度指令上限",
        "unit": "°/s",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 30.0,
        "max": 300.0,
        "step": 10.0,
        "fine_steps": [5.0, 10.0, 25.0],
        "decimals": 0,
        "default": 200.0,
        "desc": "H750 下发给 F103 的俯仰/偏航目标角速度绝对值上限。",
        "effect": "调大 → 允许大脱靶角下更激进转向；调小 → 防止大偏差时过猛打满舵引起失速。",
    },
    {
        "id": "GUIDE_LOST_HOLD_MS",
        "file": "h750/guidance.h",
        "macro": "GUIDE_LOST_HOLD_MS",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pursuit",
        "label": "丢目标指令保持时长",
        "unit": "ms",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": 0.0,
        "max": 800.0,
        "step": 20.0,
        "fine_steps": [10.0, 20.0, 50.0],
        "decimals": 0,
        "default": 300.0,
        "desc": "短暂遮挡或漏检时保持上一帧导引指令的时间。超时后释放俯仰和偏航，保留滚转。",
        "effect": "调大延长旧指令的保持时间，调小会更早撤掉导引差模。",
    },
    {
        "id": "GUIDE_CAM_TILT_DEG",
        "file": "h750/guidance.h",
        "macro": "GUIDE_CAM_TILT_DEG",
        "chips": ["h750"],
        "category": "guidance",
        "group": "pursuit",
        "label": "相机俯仰安装角（朝下正）",
        "unit": "°",
        "codec": "float",
        "suffix": "f",
        "scale": 1,
        "min": -20.0,
        "max": 30.0,
        "step": 0.5,
        "fine_steps": [0.2, 0.5, 1.0],
        "decimals": 1,
        "default": 10.0,
        "needs_calibration": True,
        "desc": "相机光轴相对镖体长轴的固定下倾安装角，制导前会从俯仰视线角中扣除。",
        "effect": "若实飞总是打高或打低，可直接微调此安装角补偿俯仰零偏（当前待实拍/飞行标定）。",
    },
    # ────────────────────────── 姿态与控制：方案 A 偏航过载内环 ──────────────────────────
    {
        "id": "F103_PN_KA_FF_Q4",
        "file": "f103/control_mode.h",
        "macro": "F103_PN_KA_FF_Q4",
        "chips": ["f103"],
        "category": "control",
        "group": "pn_inner",
        "label": "方案 A 过载前馈增益（Ka_ff）",
        "unit": "µs/(m/s²)",
        "codec": "int",
        "suffix": "",
        "scale": 16,
        "min": 0.0,
        "max": 60.0,
        "step": 1.0,
        "fine_steps": [0.5, 1.0, 2.0],
        "decimals": 2,
        "default": 14.0,
        "desc": "方案 A 偏航过载前馈项 Ka_ff · ay_cmd（Q4 存储，14.0 对应 224，原 28.0×0.5，在启用时刻后投入）。",
        "effect": "提供对抗静稳定风标力矩的主舵量，加快侧向过载建立。",
    },
    {
        "id": "F103_PN_FF_START_US",
        "file": "f103/control_mode.h",
        "macro": "F103_PN_FF_START_US",
        "chips": ["f103"],
        "category": "control",
        "group": "pn_inner",
        "label": "方案 A 过载前馈启用时刻",
        "unit": "s",
        "codec": "int",
        "suffix": "u",
        "scale": 1000000,
        "min": 0.0,
        "max": 2.5,
        "step": 0.05,
        "fine_steps": [0.02, 0.05, 0.1],
        "decimals": 2,
        "default": 1.2,
        "desc": "相对发射触发后启用偏航过载前馈的时间门限（默认 1.20 s，此前仅执行过载反馈 + 陀螺阻尼）。",
        "effect": "推迟前馈可避免前段高动压时过载超调，后段再加入前馈辅助对抗气动恢复力矩。",
    },
    {
        "id": "F103_PN_KA_FB_Q4",
        "file": "f103/control_mode.h",
        "macro": "F103_PN_KA_FB_Q4",
        "chips": ["f103"],
        "category": "control",
        "group": "pn_inner",
        "label": "方案 A 过载反馈增益（Ka_fb）",
        "unit": "µs/(m/s²)",
        "codec": "int",
        "suffix": "",
        "scale": 16,
        "min": 0.0,
        "max": 50.0,
        "step": 1.0,
        "fine_steps": [0.5, 1.0, 2.0],
        "decimals": 2,
        "default": 22.0,
        "desc": "方案 A 偏航过载闭环误差增益 Ka_fb · (ay_cmd − ay_R_filt)（Q4 存储，22.0 对应 352）。",
        "effect": "闭环补偿气动舵效不确定度与常值偏置，过大易放大加速度计噪声。",
    },
    {
        "id": "F103_PN_KD_R_Q8",
        "file": "f103/control_mode.h",
        "macro": "F103_PN_KD_R_Q8",
        "chips": ["f103"],
        "category": "control",
        "group": "pn_inner",
        "label": "方案 A 偏航陀螺阻尼（Kd_r）",
        "unit": "µs/(°/s)",
        "codec": "int",
        "suffix": "",
        "scale": 256,
        "min": 0.2,
        "max": 2.0,
        "step": 0.05,
        "fine_steps": [0.01, 0.05, 0.1],
        "decimals": 4,
        "default": 0.921875,
        "desc": "方案 A 内环偏航角速率阻尼 −Kd_r · r（Q8 存储，236 对应 0.921875，与原纯 P 内环 0.92 对齐）。",
        "effect": "抑制短周期摆尾振荡，保障过载闭环相位裕度。",
    },
    # ────────────────────────── 姿态与控制：导引内环 ──────────────────────────
    {
        "id": "F103_GUIDE_ENABLE",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_ENABLE",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "启用 F103 导引内环",
        "unit": "",
        "codec": "bool",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 1,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 1,
        "desc": "开启后收到 H750 跟踪指令时叠加俯仰和偏航。关闭后仅保留已启用的滚转环。",
        "effect": "首飞仅验证滚转稳定时可先关闭，确认稳后再打开。",
    },
    {
        "id": "F103_GUIDE_PITCH_ENABLE",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_PITCH_ENABLE",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "俯仰导引与阻尼使能",
        "unit": "",
        "codec": "bool",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 1,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 0,
        "desc": "1=正常启用俯仰跟踪与俯仰陀螺阻尼；0=屏蔽俯仰输出（P=0），把全部舵面余量让给滚转与偏航。",
        "effect": "关闭后偏航可用余量增加约 65~90 µs，适合单独验证偏航性能；恢复时直接改为 1。",
    },
    {
        "id": "F103_GUIDE_KW_PITCH_Q4",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_KW_PITCH_Q4",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "俯仰内环增益（Kw_pitch）",
        "unit": "/s",
        "codec": "int",
        "suffix": "",
        "scale": 16,
        "min": 1.0,
        "max": 20.0,
        "step": 0.25,
        "fine_steps": [0.25, 0.5, 1.0],
        "decimals": 2,
        "default": 14.0,
        "desc": "俯仰角速度闭环带宽增益（底层 Q4 定点存储，14.0 /s 对应 224）。理论相位裕度 45° 上限约 14.3 /s。",
        "effect": "调大 → 俯仰响应更迅速、抗扰更强，但超过 ~14 /s 易引发高频抖振；调小 → 动作更柔顺。",
    },
    {
        "id": "F103_GUIDE_KW_YAW_Q4",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_KW_YAW_Q4",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "偏航内环增益（Kw_yaw）",
        "unit": "/s",
        "codec": "int",
        "suffix": "",
        "scale": 16,
        "min": 1.0,
        "max": 32.0,
        "step": 0.25,
        "fine_steps": [0.25, 0.5, 1.0],
        "decimals": 2,
        "default": 14.0,
        "needs_calibration": True,
        "desc": "偏航角速度闭环带宽增益（底层 Q4 存储）。当前与俯仰对称设为 14.0 /s（对应 224），理论上限约 14.3 /s。",
        "effect": "调大 → 偏航修正更有力，但过大易左右高频摆尾；若实测偏航偏慢可在 8 ~ 14 /s 区间上调。",
    },
    {
        "id": "F103_GUIDE_V10",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_V10",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "速度调度基准速度（V）",
        "unit": "m/s",
        "codec": "int",
        "suffix": "",
        "scale": 10,
        "min": 8.0,
        "max": 30.0,
        "step": 0.5,
        "fine_steps": [0.5, 1.0, 2.0],
        "decimals": 1,
        "default": 14.0,
        "desc": "动压速度调度基准（舵偏按 1/(V/17)² 缩放，当前按 REC00026 中末段空速设为 14.0 m/s，自动补偿动压约 1.47×）。",
        "effect": "按实测巡航速度填写：填小 → 舵偏自动放大（适配低速飞镖）；填大 → 舵偏缩小（适配高速发射）。",
    },
    {
        "id": "F103_GUIDE_MAX_US",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_MAX_US",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "三轴混控单路最大偏置",
        "unit": "µs",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 45,
        "max": 350,
        "step": 15,
        "fine_steps": [5, 15, 30],
        "decimals": 0,
        "default": 300,
        "desc": "跟踪时每路总偏置上限。优先分配滚转，余量不足时等比缩小俯仰和偏航目标（300 µs ≈ 20°）。",
        "effect": "调大 → 极限机动能力更强，但超 15° 气动阻力剧增且可能触机械限位；调小 → 更保守安全。",
    },
    {
        "id": "F103_GUIDE_SLEW_US",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_SLEW_US",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "舵面斜率限制",
        "unit": "µs/ms",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 1,
        "max": 20,
        "step": 1,
        "fine_steps": [1, 2],
        "decimals": 0,
        "default": 5,
        "desc": "限制导引、接管和断流回退时的每毫秒脉宽变化（5 µs/ms 对应每 20 ms 周期最多 100 µs）。显式回中、无效采样及会话结束直接回中。",
        "effect": "调大 → 舵机转向更干脆；调小 → 明显抑制高频锯齿抖动、保护舵机齿轮。",
    },
    {
        "id": "F103_GUIDE_TIMEOUT_US",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_TIMEOUT_US",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "导引包断流超时",
        "unit": "ms",
        "codec": "int",
        "suffix": "u",
        "scale": 1000,
        "min": 40,
        "max": 500,
        "step": 10,
        "fine_steps": [10, 20, 50],
        "decimals": 0,
        "default": 100,
        "desc": "超过该时间未收到新的跟踪包时撤掉俯仰和偏航，滚转保持工作。",
        "effect": "调大可容忍更长的断流，调小可更快退出导引。心跳失联仍会强制回中。",
    },
    # ────────────────────────── 姿态与控制：滚转角度 PD ──────────────────────────
    {
        "id": "F103_ROLL_ENABLE",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_ENABLE",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "启用全程滚转控制",
        "unit": "",
        "codec": "bool",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 1,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 1,
        "desc": "从确认发射的样本起积分 X 轴角速度，用四路共模偏置回到初始滚转姿态。",
        "effect": "关闭后全程不施加滚转共模。俯仰和偏航仍由导引开关控制。",
    },
    {
        "id": "F103_ROLL_ANGLE_KP_Q8",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_ANGLE_KP_Q8",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "滚转角度比例增益（Kθ）",
        "unit": "µs/°",
        "codec": "int",
        "suffix": "",
        "scale": 256,
        "min": 0.0,
        "max": 8.0,
        "step": 0.125,
        "fine_steps": [0.125, 0.25, 0.5],
        "decimals": 3,
        "default": 2.25,
        "desc": "相对触发时刻的滚转角每偏离 1° 所需的回正脉宽。即使滚转已经停止，角度偏差仍产生控制量。",
        "effect": "增大可加快回正，过大会超调或振荡。设为 0 时只保留速率和角加速度反馈。",
    },
    {
        "id": "F103_ROLL_KP_Q4",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_KP_Q4",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "滚转角度微分增益（Kω）",
        "unit": "µs/(°/s)",
        "codec": "int",
        "suffix": "",
        "scale": 16,
        "min": 0.0,
        "max": 12.0,
        "step": 0.125,
        "fine_steps": [0.0625, 0.25, 0.5],
        "decimals": 4,
        "default": 0.4375,
        "desc": "使用低通后的 X 轴角速度作为角度 PD 的微分项，与速率环比例项共用一个系数。",
        "effect": "阻尼过小容易越过零点，过大可能拖慢回正或因舵机延迟产生振荡。",
    },
    {
        "id": "F103_ROLL_KD_Q8",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_KD_Q8",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "滚转角加速度反馈（Kα）",
        "unit": "µs/(°/s²)",
        "codec": "int",
        "suffix": "",
        "scale": 256,
        "min": 0.0,
        "max": 0.25,
        "step": 0.004,
        "fine_steps": [0.004, 0.01, 0.02],
        "decimals": 5,
        "default": 0.01171875,
        "desc": "速率环的微分项，使用低通差分估计角加速度，独立于角度 PD 的角速度项。",
        "effect": "增大可加强对快速变化的响应，过大会放大陀螺噪声。设为 0 时只保留角度 PD。",
    },
    {
        "id": "F103_ROLL_LIMIT_US",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_LIMIT_US",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "滚转单路偏置上限",
        "unit": "µs",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 45,
        "max": 350,
        "step": 15,
        "fine_steps": [5, 15, 30],
        "decimals": 0,
        "default": 300,
        "desc": "滚转环输出到四片舵机的共模偏置绝对值上限（300 µs ≈ 20°）。",
        "effect": "调大 → 允许更大反滚力矩；调小 → 防止出膛大扰动打满舵产生过大阻力。",
    },
    {
        "id": "F103_ROLL_ACC_LIMIT",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_ACC_LIMIT",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "微分角加速度限幅",
        "unit": "°/s²",
        "codec": "int",
        "suffix": "",
        "scale": 10,
        "min": 100,
        "max": 3000,
        "step": 50,
        "fine_steps": [50, 100, 200],
        "decimals": 0,
        "default": 1000,
        "desc": "角加速度反馈的硬限幅（底层为 0.1 °/s² 单位，1000 °/s² 对应 10000）。",
        "effect": "仅限制角加速度项在冲击时的贡献，不改变角度估计。",
    },
    # ────────────────────────── 姿态与控制：四路舵机中立点 ──────────────────────────
    {
        "id": "F103_NEUTRAL_US_1",
        "file": "f103/control_mode.h",
        "macro": "F103_NEUTRAL_US_1",
        "chips": ["f103"],
        "category": "control",
        "group": "neutral",
        "label": "1 号舵中立点（左上 · PA3）",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1200,
        "max": 1800,
        "step": 5,
        "fine_steps": [1, 5, 15],
        "decimals": 0,
        "default": 1434,
        "desc": "尾视图左上舵机（TIM2 CH4）的零位脉宽，每 15 µs 约 1°。",
        "effect": "调整此项使 1 号舵面与镖体纵轴完全平齐。",
    },
    {
        "id": "F103_NEUTRAL_US_2",
        "file": "f103/control_mode.h",
        "macro": "F103_NEUTRAL_US_2",
        "chips": ["f103"],
        "category": "control",
        "group": "neutral",
        "label": "2 号舵中立点（左下 · PA2）",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1200,
        "max": 1800,
        "step": 5,
        "fine_steps": [1, 5, 15],
        "decimals": 0,
        "default": 1436,
        "desc": "尾视图左下舵机（TIM2 CH3）的零位脉宽，每 15 µs 约 1°。",
        "effect": "调整此项使 2 号舵面与镖体纵轴完全平齐。",
    },
    {
        "id": "F103_NEUTRAL_US_3",
        "file": "f103/control_mode.h",
        "macro": "F103_NEUTRAL_US_3",
        "chips": ["f103"],
        "category": "control",
        "group": "neutral",
        "label": "3 号舵中立点（右下 · PA1）",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1200,
        "max": 1800,
        "step": 5,
        "fine_steps": [1, 5, 15],
        "decimals": 0,
        "default": 1512,
        "desc": "尾视图右下舵机（TIM2 CH2）的零位脉宽，每 15 µs 约 1°。",
        "effect": "调整此项使 3 号舵面与镖体纵轴完全平齐。",
    },
    {
        "id": "F103_NEUTRAL_US_4",
        "file": "f103/control_mode.h",
        "macro": "F103_NEUTRAL_US_4",
        "chips": ["f103"],
        "category": "control",
        "group": "neutral",
        "label": "4 号舵中立点（右上 · PA0）",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1200,
        "max": 1800,
        "step": 5,
        "fine_steps": [1, 5, 15],
        "decimals": 0,
        "default": 1561,
        "desc": "尾视图右上舵机（TIM2 CH1）的零位脉宽，每 15 µs 约 1°。",
        "effect": "调整此项使 4 号舵面与镖体纵轴完全平齐。",
    },
]

PARAM_BY_ID: Dict[str, Dict[str, Any]] = {p["id"]: p for p in PARAMETERS}

_DEFINE_RE_CACHE: Dict[str, re.Pattern] = {}


def _macro_pattern(macro: str) -> re.Pattern:
    pat = _DEFINE_RE_CACHE.get(macro)
    if pat is None:
        # Match: ^(#define <MACRO><ws>)(<value_token>)(<trailing ws/comment + optional CR>)$
        pat = re.compile(
            rf"^([ \t]*#define[ \t]+{re.escape(macro)}[ \t]+)"
            rf"(\([^)\r\n]+\)|\"[^\"\r\n]*\"|[^\s/\r\n]+)"
            rf"([ \t]*(?:/\*.*?\*/|//[^\r\n]*)?\r?)$",
            re.MULTILINE,
        )
        _DEFINE_RE_CACHE[macro] = pat
    return pat


def _parse_numeric_token(token: str) -> float:
    s = token.strip()
    if s.startswith("(") and s.endswith(")"):
        s = s[1:-1].strip()
    s = re.sub(r"[uUlLfF]+$", "", s)
    return float(s)


def format_macro_value(param: Dict[str, Any], ui_value: Any) -> str:
    codec = param["codec"]
    scale = param.get("scale", 1)
    suffix = param.get("suffix", "")
    if codec == "bool":
        return "1" if int(round(float(ui_value))) else "0"
    if codec == "int":
        raw = int(round(float(ui_value) * scale))
        if raw < 0:
            return f"({raw})"
        return f"{raw}{suffix}"
    if codec == "float":
        raw = float(ui_value) * scale
        if raw == 0.0:
            return "0.0f"
        if abs(raw) < 1e-2:
            # Clean scientific notation like 1e-4f or 2.5e-4f
            mant, exp = f"{raw:.4e}".split("e")
            mant = mant.rstrip("0").rstrip(".")
            return f"{mant}e{int(exp)}f"
        text = f"{raw:.4f}".rstrip("0").rstrip(".")
        if "." not in text:
            text += ".0"
        return f"{text}{suffix}"
    raise ValueError(f"Unsupported codec: {codec}")


def raw_to_ui_value(param: Dict[str, Any], token: str) -> Any:
    raw = _parse_numeric_token(token)
    codec = param["codec"]
    scale = param.get("scale", 1)
    if codec == "bool":
        return 1 if int(round(raw)) != 0 else 0
    ui = raw / scale
    if codec == "int" and scale == 1:
        return int(round(ui))
    decimals = param.get("decimals", 3)
    return round(ui, max(decimals + 2, 4))


def validate_values(values: Dict[str, Any]) -> Tuple[Dict[str, Any], List[str], List[str]]:
    """Validate proposed UI values. Returns (normalized_values, errors, warnings)."""
    normalized: Dict[str, Any] = {}
    errors: List[str] = []
    warnings: List[str] = []

    for pid, val in values.items():
        param = PARAM_BY_ID.get(pid)
        if not param:
            errors.append(f"未知参数：{pid}")
            continue
        try:
            fval = float(val)
        except (TypeError, ValueError):
            errors.append(f"{param['label']} 必须是有效数字")
            continue
        if not math.isfinite(fval):
            errors.append(f"{param['label']} 数值非法（NaN/Inf）")
            continue
        lo, hi = float(param["min"]), float(param["max"])
        if fval < lo - 1e-9 or fval > hi + 1e-9:
            errors.append(f"{param['label']} 超出安全范围 [{lo}, {hi}]")
            continue
        if param["codec"] == "bool":
            norm: Any = 1 if int(round(fval)) != 0 else 0
        elif param["codec"] == "int" and param.get("scale", 1) == 1:
            norm = int(round(fval))
        else:
            norm = round(fval, max(param.get("decimals", 3) + 2, 4))
        normalized[pid] = norm

    # Safety cross-checks
    if "DART_DET_SMALL_AREA_MIN" in normalized and "DART_DET_AREA_MIN" in normalized:
        if normalized["DART_DET_SMALL_AREA_MIN"] >= normalized["DART_DET_AREA_MIN"]:
            errors.append("远距兜底最小面积必须小于绿色与中值支持门槛")
    if "F103_GUIDE_KW_YAW_Q4" in normalized and normalized["F103_GUIDE_KW_YAW_Q4"] > 15.0:
        warnings.append("提示：偏航内环增益 Kw_yaw > 15 /s 已超过理论 45° 相位裕度上限，请先台架确认无振荡。")
    if "F103_GUIDE_KW_PITCH_Q4" in normalized and normalized["F103_GUIDE_KW_PITCH_Q4"] > 15.0:
        warnings.append("提示：俯仰内环增益 Kw_pitch > 15 /s 已超过理论 45° 相位裕度上限，请先台架确认无振荡。")
    if "GUIDE_LOS_Q_ACC" in normalized and normalized["GUIDE_LOS_Q_ACC"] < 0.5:
        warnings.append("提示：视线角卡尔曼 Q_ACC < 0.5 会带来较明显的跟踪滞后，请观察右侧阶跃曲线。")

    return normalized, errors, warnings


def read_current_values(root: Path = ROOT) -> Dict[str, Any]:
    """Read live parameter values directly from the C headers."""
    file_cache: Dict[str, str] = {}
    result: Dict[str, Any] = {}
    for param in PARAMETERS:
        rel = param["file"]
        if rel not in file_cache:
            file_cache[rel] = (root / rel).read_text(encoding="utf-8")
        m = _macro_pattern(param["macro"]).search(file_cache[rel])
        if not m:
            raise RuntimeError(f"Macro {param['macro']} not found in {rel}")
        result[param["id"]] = raw_to_ui_value(param, m.group(2))
    return result


def _replace_macro(content: str, macro: str, replacement_token: str) -> str:
    pat = _macro_pattern(macro)
    match = pat.search(content)
    if not match:
        raise RuntimeError(f"Macro {macro} not found for replacement")
    return pat.sub(lambda m: f"{m.group(1)}{replacement_token}{m.group(3)}", content, count=1)


def compute_header_updates(
    proposed_values: Dict[str, Any], root: Path = ROOT
) -> Tuple[Dict[str, str], List[str], List[Dict[str, Any]], List[str]]:
    """Compute new file contents, affected chips, diffs, and warnings without writing to disk."""
    current = read_current_values(root)
    merged = dict(current)
    merged.update(proposed_values)
    normalized, errors, warnings = validate_values(merged)
    if errors:
        raise ValueError("；".join(errors))

    # Determine which files/macros actually changed
    changed_params: List[Dict[str, Any]] = []
    affected_chips = set()
    for p in PARAMETERS:
        pid = p["id"]
        old_token = format_macro_value(p, current[pid])
        new_token = format_macro_value(p, normalized[pid])
        if old_token != new_token:
            changed_params.append(p)
            affected_chips.update(p["chips"])

    updated_files: Dict[str, str] = {}
    original_files: Dict[str, str] = {}

    def load_file(rel: str) -> str:
        if rel not in updated_files:
            raw = (root / rel).read_bytes().decode("utf-8")
            original_files[rel] = raw
            updated_files[rel] = raw
        return updated_files[rel]

    for p in changed_params:
        rel = p["file"]
        content = load_file(rel)
        new_token = format_macro_value(p, normalized[p["id"]])
        updated_files[rel] = _replace_macro(content, p["macro"], new_token)

        # Cross-header synchronization for trigger threshold
        if p["id"] == "DART_AUTO_THRESHOLD_MG":
            g_val = float(normalized[p["id"]])
            mg = int(round(g_val * 1000.0))
            # Sync INFO.TXT threshold text in common/auto_record.h
            text_token = f'"{mg / 1000.0:.3f}g(X)"'
            updated_files["common/auto_record.h"] = _replace_macro(
                load_file("common/auto_record.h"), "DART_AUTO_THRESHOLD_TEXT", text_token
            )

    diffs: List[Dict[str, Any]] = []
    final_files: Dict[str, str] = {}
    for rel, new_text in sorted(updated_files.items()):
        old_text = original_files[rel]
        if old_text != new_text:
            final_files[rel] = new_text
            diff_lines = list(
                difflib.unified_diff(
                    old_text.splitlines(),
                    new_text.splitlines(),
                    fromfile=f"a/{rel}",
                    tofile=f"b/{rel}",
                    lineterm="",
                    n=1,
                )
            )
            diffs.append({"file": rel, "diff": "\n".join(diff_lines)})

    return final_files, sorted(affected_chips), diffs, warnings


def write_header_updates(
    proposed_values: Dict[str, Any], root: Path = ROOT
) -> Tuple[List[str], List[Dict[str, Any]], List[str]]:
    """Atomically write validated parameter changes back to C headers (preserving CRLF/LF)."""
    final_files, affected_chips, diffs, warnings = compute_header_updates(proposed_values, root)
    backups: Dict[str, bytes] = {}
    try:
        for rel in final_files:
            backups[rel] = (root / rel).read_bytes()
        for rel, text in final_files.items():
            target = root / rel
            tmp = target.with_suffix(target.suffix + ".tmp")
            tmp.write_bytes(text.encode("utf-8"))
            tmp.replace(target)
    except Exception:
        for rel, raw in backups.items():
            (root / rel).write_bytes(raw)
        raise
    return affected_chips, diffs, warnings
