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
        "subtitle": "H750 视线角卡尔曼滤波与外环追踪律",
        "chip": "h750",
        "groups": [
            {"id": "kalman", "title": "视线角卡尔曼滤波", "desc": "平滑视觉抖动并抑制滞后（右侧实时预览 10° 阶跃响应）"},
            {"id": "pursuit", "title": "外环追踪律", "desc": "视线角到角速度指令的映射、限幅与丢目标策略"},
            {"id": "bench_h750", "title": "台架调试选项", "desc": "仅限室内台架测试，正式飞行务必保持关闭"},
        ],
    },
    {
        "id": "control",
        "label": "姿态与控制",
        "subtitle": "F103 1 kHz 导引内环、滚转 PD+I 与舵机中立点",
        "chip": "f103",
        "groups": [
            {"id": "guide_inner", "title": "导引角速度内环", "desc": "1 kHz 陀螺闭环与速度调度力矩分配"},
            {"id": "roll_pid", "title": "前段滚转控制（PD + 积分）", "desc": "发射后 0 ~ 0.8 s 抑制弹体滚转，导引接管后让位"},
            {"id": "neutral", "title": "四路舵机中立点", "desc": "逐路机械零位微调（每 15 µs 约 1° 舵偏）"},
            {"id": "bench_f103", "title": "台架固定指令测试", "desc": "忽略通信包直接打舵，正式飞行务必关闭"},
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
        "default": 2400,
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
        "default": 4.0,
        "desc": "OV5640 手动模拟增益（底层寄存器步进为 1/16 倍，4.0× 对应 64u）。",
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
        "label": "主流程最小像素面积",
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
        "desc": "经过 3×3 中值滤波后直接通过的绿色连通域最小像素数。",
        "effect": "调大 → 减少零星绿点误检；调小 → 更早识别远距离小光斑。",
    },
    {
        "id": "DART_DET_SMALL_AREA_MIN",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_SMALL_AREA_MIN",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "远距兜底最小面积",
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
        "desc": "主流程未检出时，在中值前原始掩膜启用峰值信噪比（SNR）兜底的最小像素数。",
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
        "id": "DART_DET_WHITE_PASSES",
        "file": "h750/green_detector.h",
        "macro": "DART_DET_WHITE_PASSES",
        "chips": ["h750"],
        "category": "vision",
        "group": "detector",
        "label": "过曝白芯并入层数",
        "unit": "层",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 6,
        "step": 1,
        "fine_steps": [1],
        "decimals": 0,
        "default": 0,
        "desc": "将紧邻绿色边缘的高亮白色核心并回目标面积的迭代次数（0 为关闭，避免把白色灯管吸成大目标）。",
        "effect": "0 最稳妥且省算力；若近距绿灯中心严重发白导致面积骤降，可试设 1~2 层。",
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
        "desc": "机体长轴（X 轴）加速度绝对值连续超过该阈值时判定发射，触发录屏与滚转/导引计时。修改后自动联动同步 F103 触发阈值与 INFO 文案。",
        "effect": "调大 → 更不易因手持晃动误触发；调小 → 轻推/低初速发射也能可靠触发。",
    },
    {
        "id": "DART_AUTO_HOLD_US",
        "file": "common/auto_record.h",
        "macro": "DART_AUTO_HOLD_US",
        "chips": ["h750"],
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
        "label": "导引接管延时",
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
        "desc": "发射触发后等待多久才开始下发 DART_GUIDE 指令（此前由 F103 滚转环稳定姿态，同时预热卡尔曼）。",
        "effect": "调大 → 给前段滚转收敛留更多时间，但压缩有效末段制导时间；调小 → 更早开始修偏。",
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
        "default": 8.0,
        "desc": "追踪法外环增益：角速度指令 ω_ref = Kq · q（例如视线偏 5°、Kq=8 时指令 40 °/s）。",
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
        "desc": "短暂遮挡或漏检时保持上一帧导引指令的时间；超过该时间后自动发零指令让舵面回中。",
        "effect": "调大 → 能撑过更长瞬时遮挡，但彻底丢失时会按旧方向多飞一阵；调小 → 丢目标后更快回中保安全。",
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
    {
        "id": "GUIDE_AFTER_DONE",
        "file": "h750/guidance.h",
        "macro": "GUIDE_AFTER_DONE",
        "chips": ["h750"],
        "category": "guidance",
        "group": "bench_h750",
        "label": "录制结束后继续导引（台架用）",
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
        "bench_only": True,
        "desc": "开启后在 10 秒录屏 DONE 结束仍重启相机继续下发导引指令，方便室内手持对灯测试舵面。",
        "effect": "仅限台架调试！正式发射务必保持关闭（0），否则落地保存结束后舵面不会锁中立。",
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
        "desc": "总开关：1 = 收到 H750 导引指令后自动接管舵面；0 = 全程仅跑滚转稳定环（纯滚转测试用）。",
        "effect": "首飞仅验证滚转稳定时可先关闭，确认稳后再打开。",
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
        "default": 8.0,
        "desc": "俯仰角速度闭环带宽增益（底层 Q4 定点存储，8.0 /s 对应 128）。理论相位裕度 45° 上限约 14.3 /s。",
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
        "max": 25.0,
        "step": 0.25,
        "fine_steps": [0.25, 0.5, 1.0],
        "decimals": 2,
        "default": 8.0,
        "needs_calibration": True,
        "desc": "偏航角速度闭环带宽增益（底层 Q4 存储）。修复 ±2000°/s 标度后已对称回调至 8.0 /s 起步，理论上限约 14.3 /s。",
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
        "default": 17.0,
        "desc": "动压速度调度基准（舵偏按 1/(V/17)² 缩放，与 17 m/s CFD 标定速度对齐）。",
        "effect": "按实测巡航速度填写：填小 → 舵偏自动放大（适配低速飞镖）；填大 → 舵偏缩小（适配高速发射）。",
    },
    {
        "id": "F103_GUIDE_MAX_US",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_MAX_US",
        "chips": ["f103"],
        "category": "control",
        "group": "guide_inner",
        "label": "导引单路最大偏置",
        "unit": "µs",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 45,
        "max": 350,
        "step": 15,
        "fine_steps": [5, 15, 30],
        "decimals": 0,
        "default": 225,
        "desc": "导引模式下单路舵机允许偏离中立点的最大脉宽（15 µs ≈ 1°，225 µs ≈ 15°）。",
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
        "default": 3,
        "desc": "每毫秒允许舵机目标脉宽的最大变化量（3 µs/ms 表示 20 ms 一帧内最多变化 60 µs ≈ 4°）。",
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
        "desc": "超过该时间未收到新的 H750 DART_GUIDE 包则退出导引（切回滚转环或中立点）。",
        "effect": "调大 → 容忍偶尔掉帧不误退出；调小 → H750 异常断联时更快回中保护。",
    },
    # ────────────────────────── 姿态与控制：滚转 PD+I ──────────────────────────
    {
        "id": "F103_ROLL_ENABLE",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_ENABLE",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "启用前段滚转控制",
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
        "desc": "触发发射后至导引接管前，用四路共模偏置抑制弹体滚转角速度。",
        "effect": "关闭后前段四路锁定中立点，仅在排查机械偏置时建议临时关闭。",
    },
    {
        "id": "F103_ROLL_KP_Q4",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_KP_Q4",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "滚转比例增益（Kp）",
        "unit": "µs/(°/s)",
        "codec": "int",
        "suffix": "",
        "scale": 16,
        "min": 0.0,
        "max": 12.0,
        "step": 0.125,
        "fine_steps": [0.0625, 0.25, 0.5],
        "decimals": 3,
        "default": 1.5,
        "desc": "滚转速率负反馈比例系数（底层 Q4 存储，1.500 对应 24，已按 ±2000°/s 换算等效原 REC00182 实飞增益）。",
        "effect": "调大 → 止滚更快更有力，但过大会高频滚转抖震；调小 → 阻尼更柔和。",
    },
    {
        "id": "F103_ROLL_KD_Q8",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_KD_Q8",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "滚转微分增益（Kd）",
        "unit": "µs/(°/s²)",
        "codec": "int",
        "suffix": "",
        "scale": 256,
        "min": 0.0,
        "max": 0.25,
        "step": 0.004,
        "fine_steps": [0.004, 0.01, 0.02],
        "decimals": 3,
        "default": 0.051,
        "desc": "角加速度微分阻尼系数（底层 Q8 存储，0.051 对应 13），用于压制滚转超调与抖震。",
        "effect": "调大 → 抑制超调，但过大容易把陀螺高频噪声放大成舵机嗡鸣；调小 → 舵面更安静。",
    },
    {
        "id": "F103_ROLL_KI_Q8",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_KI_Q8",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "滚转积分增益（Ki）",
        "unit": "µs/°",
        "codec": "int",
        "suffix": "",
        "scale": 256,
        "min": 0.0,
        "max": 8.0,
        "step": 0.125,
        "fine_steps": [0.125, 0.25, 0.5],
        "decimals": 3,
        "default": 1.75,
        "desc": "弱积分系数（底层 Q8 存储，1.750 对应 448），专门消除舵面装配不对称引起的常值慢滚。",
        "effect": "调大 → 更快消掉常值慢滚偏置，但过大会引入低频摆动；设 0 则纯 PD 控制。",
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
        "default": 225,
        "desc": "滚转环输出到四片舵机的共模偏置绝对值上限（225 µs ≈ 15°）。",
        "effect": "调大 → 允许更大反滚力矩；调小 → 防止出膛大扰动打满舵产生过大阻力。",
    },
    {
        "id": "F103_ROLL_INT_DELAY_MS",
        "file": "f103/control_mode.h",
        "macro": "F103_ROLL_INT_DELAY_MS",
        "chips": ["f103"],
        "category": "control",
        "group": "roll_pid",
        "label": "积分投入延时",
        "unit": "ms",
        "codec": "int",
        "suffix": "",
        "scale": 1,
        "min": 0,
        "max": 1000,
        "step": 20,
        "fine_steps": [10, 20, 50],
        "decimals": 0,
        "default": 200,
        "desc": "发射触发后延迟投入滚转积分项的时间，避开出膛瞬间的剧烈扰动以防积分饱和。",
        "effect": "调大 → 更保守避免初期积分过冲；调小 → 更早开始修正装配常值偏置。",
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
        "desc": "滚转 D 项角加速度估计值的硬限幅（底层为 0.1 °/s² 单位，1000 °/s² 对应 10000）。",
        "effect": "限制瞬时冲击下 D 项的最大输出贡献，防止突发尖峰打坏舵机。",
    },
    # ────────────────────────── 姿态与控制：四路舵机中立点 ──────────────────────────
    {
        "id": "F103_NEUTRAL_US_1",
        "file": "f103/control_mode.h",
        "macro": "F103_NEUTRAL_US_1",
        "chips": ["f103"],
        "category": "control",
        "group": "neutral",
        "label": "1 号舵中立点（左上 · PA0）",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1200,
        "max": 1800,
        "step": 5,
        "fine_steps": [1, 5, 15],
        "decimals": 0,
        "default": 1379,
        "desc": "尾视图左上舵机（TIM2 CH1）的零位脉宽，每 15 µs 约 1°。",
        "effect": "调整此项使 1 号舵面与镖体纵轴完全平齐。",
    },
    {
        "id": "F103_NEUTRAL_US_2",
        "file": "f103/control_mode.h",
        "macro": "F103_NEUTRAL_US_2",
        "chips": ["f103"],
        "category": "control",
        "group": "neutral",
        "label": "2 号舵中立点（左下 · PA1）",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1200,
        "max": 1800,
        "step": 5,
        "fine_steps": [1, 5, 15],
        "decimals": 0,
        "default": 1458,
        "desc": "尾视图左下舵机（TIM2 CH2）的零位脉宽，每 15 µs 约 1°。",
        "effect": "调整此项使 2 号舵面与镖体纵轴完全平齐。",
    },
    {
        "id": "F103_NEUTRAL_US_3",
        "file": "f103/control_mode.h",
        "macro": "F103_NEUTRAL_US_3",
        "chips": ["f103"],
        "category": "control",
        "group": "neutral",
        "label": "3 号舵中立点（右下 · PA2）",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1200,
        "max": 1800,
        "step": 5,
        "fine_steps": [1, 5, 15],
        "decimals": 0,
        "default": 1500,
        "desc": "尾视图右下舵机（TIM2 CH3）的零位脉宽，2026-12-13 标定为 1500 µs。",
        "effect": "调整此项使 3 号舵面与镖体纵轴完全平齐。",
    },
    {
        "id": "F103_NEUTRAL_US_4",
        "file": "f103/control_mode.h",
        "macro": "F103_NEUTRAL_US_4",
        "chips": ["f103"],
        "category": "control",
        "group": "neutral",
        "label": "4 号舵中立点（右上 · PA3）",
        "unit": "µs",
        "codec": "int",
        "suffix": "u",
        "scale": 1,
        "min": 1200,
        "max": 1800,
        "step": 5,
        "fine_steps": [1, 5, 15],
        "decimals": 0,
        "default": 1511,
        "desc": "尾视图右上舵机（TIM2 CH4）的零位脉宽，每 15 µs 约 1°。",
        "effect": "调整此项使 4 号舵面与镖体纵轴完全平齐。",
    },
    # ────────────────────────── 姿态与控制：台架单轴固定指令 ──────────────────────────
    {
        "id": "F103_GUIDE_TEST",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_TEST",
        "chips": ["f103"],
        "category": "control",
        "group": "bench_f103",
        "label": "固定指令单轴测试（台架用）",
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
        "bench_only": True,
        "desc": "开启后忽略 H750 导引包，直接按下方固定俯仰/偏航角速度指令驱动舵面，用于核对 bq 分配矩阵符号与方向。",
        "effect": "严禁开启状态发射！仅用于台架静态观察四片舵实际偏转方向。",
    },
    {
        "id": "F103_GUIDE_TEST_WY10",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_TEST_WY10",
        "chips": ["f103"],
        "category": "control",
        "group": "bench_f103",
        "label": "台架固定俯仰指令（抬头正）",
        "unit": "°/s",
        "codec": "int",
        "suffix": "",
        "scale": 10,
        "min": -200.0,
        "max": 200.0,
        "step": 10.0,
        "fine_steps": [5.0, 10.0, 50.0],
        "decimals": 0,
        "default": 0.0,
        "desc": "仅在 F103_GUIDE_TEST=1 时生效，给定固定俯仰角速度目标值。",
        "effect": "正值应令四片舵产生抬头力矩；负值产生低头力矩。",
    },
    {
        "id": "F103_GUIDE_TEST_WZ10",
        "file": "f103/control_mode.h",
        "macro": "F103_GUIDE_TEST_WZ10",
        "chips": ["f103"],
        "category": "control",
        "group": "bench_f103",
        "label": "台架固定偏航指令（左转正）",
        "unit": "°/s",
        "codec": "int",
        "suffix": "",
        "scale": 10,
        "min": -200.0,
        "max": 200.0,
        "step": 10.0,
        "fine_steps": [5.0, 10.0, 50.0],
        "decimals": 0,
        "default": -200.0,
        "desc": "仅在 F103_GUIDE_TEST=1 时生效，给定固定偏航角速度目标值。",
        "effect": "正值应令四片舵产生左转力矩；负值产生右转力矩。",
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
    if normalized.get("F103_GUIDE_TEST") == 1:
        warnings.append("警告：已开启 F103 台架固定指令测试（F103_GUIDE_TEST=1），正式发射前务必关闭！")
    if normalized.get("GUIDE_AFTER_DONE") == 1:
        warnings.append("警告：已开启录制后继续导引（GUIDE_AFTER_DONE=1），仅限台架调试，正式发射前务必关闭！")
    if "DART_DET_SMALL_AREA_MIN" in normalized and "DART_DET_AREA_MIN" in normalized:
        if normalized["DART_DET_SMALL_AREA_MIN"] >= normalized["DART_DET_AREA_MIN"]:
            errors.append("远距兜底最小面积必须小于主流程最小像素面积")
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
            # Sync F103_TRIGGER_AXIS_LSB in f103/control_mode.h (±24g -> 32768 LSB)
            lsb = int(round(mg * 32768.0 / 24000.0))
            updated_files["f103/control_mode.h"] = _replace_macro(
                load_file("f103/control_mode.h"), "F103_TRIGGER_AXIS_LSB", str(lsb)
            )
            affected_chips.update(["f103", "h750"])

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
