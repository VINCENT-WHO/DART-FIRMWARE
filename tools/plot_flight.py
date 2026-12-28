#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy>=1.24", "matplotlib>=3.7"]
# ///
"""离线出图：uv run tools/plot_flight.py 75 或传入 TF 卡 REC 目录。详见 docs/实飞出图.md。"""
from __future__ import annotations

import argparse
import csv
import json
import logging
import math
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
import numpy as np

OUTPUTS = Path(__file__).resolve().parents[1] / 'outputs'
# 旧图的参考模型，不从当前工作树反推历史固件。
K_R = 21812 * 512 * 10 / ((65536 * 16 // 256 * 100) * (140 * 140 * 256 // (170 * 170)))
INK, GRAY, GRID = '#162f46', '#5b7086', '#e0e8ef'
BLUE, GREEN, RED, ORANGE, PURPLE = '#1967c2', '#008575', '#ce3548', '#cf570e', '#6542d6'
CHANNELS = [BLUE, '#00a882', '#758390', ORANGE]
REF_COLORS = ['#10876a', '#e17c0b', '#cc4458', '#276497', '#92744d']


def table(path):
    if not path.is_file():
        return []
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def col(rows, key):
    return np.array([float(r[key]) for r in rows])


def flag(rows, key, default=False):
    return np.array([r.get(key, str(default)) in ('True', '1') for r in rows], dtype=bool)


def first(times, mask):
    return float(times[mask][0]) if mask.any() else None


def check_time(t, label):
    if not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError(f'{label} 时间戳无效、重复或倒序，请检查记录')


def attitude(t, gyro, acc, n):
    """与原图一致：前置静止段估零偏，姿态从触发时刻开始，机头右转为正。"""
    raw_g = np.rint(gyro * 32768 / 2000)
    raw_a = np.linalg.norm(np.rint(acc * 32768 / 24), axis=1)
    still = (t < -.05) & (np.abs(raw_g) <= 49).all(axis=1) & (raw_a >= 1229) & (raw_a <= 1502)
    count = int(np.argmax(~still))
    if count < 10:
        return None, count
    ax, ay, az = acc[:count].mean(axis=0)
    theta = -math.atan2(ax, math.hypot(ay, az)) / 2
    phi = math.atan2(ay, az) / 2
    cp, sp, cr, sr = math.cos(theta), math.sin(theta), math.cos(phi), math.sin(phi)
    q = np.empty((n, 4))
    q[0] = cp * cr, cp * sr, sp * cr, -sp * sr
    start = np.searchsorted(t, 0.)
    sl = slice(start, start + n)
    delta = np.deg2rad(gyro[sl][1:] - gyro[:count].mean(axis=0)) * np.diff(t[sl])[:, None]
    angle = np.linalg.norm(delta, axis=1)
    xyz = delta * (.5 * np.sinc(angle / (2 * np.pi)))[:, None]
    for i, (c, (a, b, d)) in enumerate(zip(np.cos(angle / 2), xyz)):
        w, x, y, z = q[i]
        q[i+1] = (w*c-x*a-y*b-z*d, w*a+x*c+y*d-z*b, w*b-x*d+y*c+z*a, w*d+x*b-y*a+z*c)
        q[i+1] /= np.linalg.norm(q[i+1])
    w, x, y, z = q.T
    roll = np.arctan2(2*(y*z+w*x), 1-2*(x*x+y*y))
    pitch = np.arcsin(np.clip(2*(x*z-w*y), -1, 1))
    yaw = np.arctan2(-2*(x*y+w*z), 1-2*(y*y+z*z))
    return np.rad2deg([roll, pitch, yaw]), count


def smooth_diff(t, values):
    # 先重采样，按实际时间步长构造 6.5 ms 的对称高斯核，避免把非 1 kHz 数据当 1 kHz。
    grid = np.linspace(t[0], t[-1], len(t))
    dt = grid[1] - grid[0]
    half = min(len(t)-1, max(1, round(.026 / dt)))
    kernel = np.exp(-.5 * (np.arange(-half, half+1) * dt / .0065)**2)
    padded = np.pad(np.interp(grid, t, values), half, mode='reflect', reflect_type='odd')
    smooth = np.convolve(padded, kernel / kernel.sum(), mode='valid')
    return np.interp(t, grid, np.gradient(smooth, dt))


def los_score(t, deriv, est, mask):
    valid = np.isfinite(deriv)
    mask = mask & valid
    if not mask.any():
        return None
    rmse = float(np.mean((est[mask] - deriv[mask])**2)**.5)
    # 保留原图 0~100 ms 搜索范围。只是曲线配准，不代表硬件延迟。
    best, lag = math.inf, None
    if mask.sum() >= 4:
        for ms in np.arange(1001) / 10:
            shifted = t[mask] - ms / 1000
            ref = np.interp(shifted, t[valid], deriv[valid], left=np.nan, right=np.nan)
            ok = np.isfinite(ref)
            if ok.sum() >= 4:
                score = float(np.mean((ref[ok] - est[mask][ok])**2)**.5)
                if score < best:
                    best, lag = score, float(ms)
    return dict(n=int(mask.sum()), rmse_dps=rmse, lag_ms=lag)


class Flight:
    def __init__(self, root, args, reference=False):
        self.root, self.args = root, args
        self.name, self.notes = root.name, []
        src = root / 'source' if (root / 'source').is_dir() else root
        dec = root / 'decoded' if (root / 'decoded').is_dir() else root
        dlg = src / 'IMU.DLG'
        with TemporaryDirectory() as tmp:
            if dlg.is_file():
                from decode_log import decode_file
                dec = Path(tmp)
                summary = decode_file(dlg, dec)
                self.input = str(dlg)
            else:
                meta = dec / 'summary.json'
                summary = json.loads(meta.read_text(encoding='utf-8-sig')) if meta.is_file() else {}
                self.input = str(dec / 'imu.csv')
            imu = table(dec / 'imu.csv')
            rolls = table(dec / 'roll.csv')
            guide = table(dec / 'guide.csv')
        if not imu or not imu[0].get('time_from_trigger_s'):
            raise ValueError('需要含触发时刻的 IMU.DLG 或 decoded/imu.csv（不是卡上的原始 IMU.CSV）')
        for key in ('crc_or_format_errors', 'imu_sequence_gaps', 'roll_period_gaps',
                    'roll_uncertain_latches', 'truncated_tail', 'final_failed'):
            if summary.get(key):
                self.notes.append(f'{key}={summary[key]}')
        if summary.get('session_closed_marker') is False:
            self.notes.append('记录未正常关闭')
        info = src / 'INFO.TXT'
        text = info.read_text(encoding='utf-8-sig', errors='replace') if info.is_file() else ''
        events = ' '.join(e['text'] for e in summary.get('events', []))
        def number(pattern, source=text, default=None):
            m = re.search(pattern, source)
            return float(m[1]) if m else default
        session = number(r'会话编号：(\d+)')
        if session is not None and re.fullmatch(r'REC\d+', self.name, re.I) and int(self.name[3:]) != session:
            self.notes.append(f'INFO.TXT 的会话编号 {session:g} 与目录名不同，请核对来源')
        self.vision = number(r'start_us=(\d+)', events, number(r'视觉启动：.*?>=(\d+)'))
        self.enable = number(r'guide_us=(\d+)', events)
        self.exposure = number(r'曝光提前=([\d.]+)', default=10.) / 1000
        self.nrate = number(r'N_rate=([\d.]+)')
        self.rmax = number(r'r_max=([\d.]+)')
        if self.vision is not None:
            self.vision /= 1e6
        if self.enable is not None:
            self.enable /= 1e6

        t = col(imu, 'time_from_trigger_s')
        check_time(t, 'IMU')
        gyro = np.column_stack([col(imu, f'gyro_{k}_dps') for k in 'xyz'])
        acc = np.column_stack([col(imu, f'acc_{k}_g') for k in 'xyz'])
        norm = np.linalg.norm(acc, axis=1)
        if not np.isfinite(gyro).all() or not np.isfinite(norm).all():
            raise ValueError('IMU 存在非有限值')
        if not flag(imu, 'gyro_valid', True).all():
            self.notes.append('有无效陀螺样本，积分结果需复核')
        manual = None if reference else args.impact
        self.impact = manual or first(t, (t > args.after) & (norm > args.threshold) & flag(imu, 'accel_valid', True))
        self.method = '手动' if manual else '估计'
        if manual and manual > t[-1]:
            raise ValueError('--impact 超出 IMU 记录范围')
        if self.impact is None:
            self.notes.append('未检测到冲击，显示完整记录；ZEM 不计算，可指定 --impact 秒数')
        self.end = self.impact or float(t[-1])
        self.impact_g = float(norm[np.searchsorted(t, self.impact)]) if self.impact else None
        pre = (t >= 0) & (t < (self.impact or np.inf))
        self.t = t[pre]
        if len(self.t) < 3:
            raise ValueError('触发后有效 IMU 窗口不足 3 个样本')
        self.rates = gyro[pre].T * np.array([[1], [-1], [-1]])
        self.r = self.rates[2]
        self.load_roll([x for x in rolls if 0 <= float(x['time_from_launch_s']) < (self.impact or np.inf)])
        self.load_guide([x for x in guide if 0 <= float(x['capture_s']) < (self.impact or np.inf)])
        if reference:
            return
        self.load_area(table(src / 'DETECT.CSV'))
        self.euler, self.cal_n = attitude(t, gyro, acc, len(self.t))
        if self.euler is None:
            self.notes.append('触发前静止样本不足，不估算世界系姿态')
        self.full = t[t >= 0]
        g = gyro[t >= 0]
        self.integrals = np.vstack([np.zeros(3), np.cumsum((g[1:]+g[:-1]) * .5 * np.diff(self.full)[:, None], axis=0)]).T
        self.head_diff = None
        if self.euler is not None and len(self.head):
            # 原角度图用 H750 的接收时钟对齐航向，保留相对触发时间作为缺字段时的后备。
            clock, target = self.t, self.head_t
            if imu[0].get('h7_rx_us') and guide[0].get('h7_frame_end_us'):
                origin = float(imu[0]['h7_rx_us'])
                rx = (col(imu, 'h7_rx_us')[pre] - origin) % 2**32 / 1e6
                if (np.diff(rx) >= 0).all():
                    clock = rx
                    target = (self.head_end - origin) % 2**32 / 1e6 - self.exposure
            aligned = np.interp(target, clock, np.unwrap(self.euler[2], period=360))
            self.head_diff = float(np.max(np.abs((aligned-self.head+180) % 360 - 180)))
        self.score = los_score(self.th, self.deriv, self.est, ~self.frozen & (self.th >= .9))
        self.model()

    def load_roll(self, rows):
        self.tr = col(rows, 'time_from_launch_s')
        check_time(self.tr, 'PWM')
        self.ts = ((col(rows, 'sample_us') - col(rows, 'launch_us') + 2**31) % 2**32 - 2**31) / 1e6
        self.roll = col(rows, 'roll_deg')
        self.request = col(rows, 'roll_cmd_us')
        self.filtered = col(rows, 'rate_filtered_dps')
        self.acc_f = col(rows, 'acc_filtered_dps2')
        self.neutral = np.array([col(rows, f'neutral{i}_us') for i in range(1, 5)])
        self.offset = np.array([col(rows, f'pwm{i}_us') for i in range(1, 5)]) - self.neutral
        uncertain = flag(rows, 'latch_uncertain')
        self.offset[:, uncertain] = np.nan
        o1, o2, o3, o4 = self.offset
        self.common = self.offset.mean(axis=0)
        self.pitch = (o1+o2-o3-o4)/4
        self.yaw = (o1-o2-o3+o4)/4
        self.limit = col(rows, 'limit_us')
        self.limit[self.limit <= 0] = np.nan
        self.guiding = np.array([r['mode'] == 'guide' for r in rows], dtype=bool) & ~uncertain
        self.start = first(self.tr, self.guiding)
        self.sat = self.guiding & (np.abs(self.offset) >= self.limit).any(axis=0)
        self.full_yaw = first(self.tr, self.guiding & (np.abs(self.yaw) >= self.limit))
        if not rows:
            self.notes.append('无滚转/PWM 快照')
        elif not np.isfinite(self.limit).all():
            self.notes.append('部分 PWM 限幅未知')

    def load_guide(self, rows):
        self.tg = col(rows, 'capture_s')
        check_time(self.tg, '导引')
        self.active = flag(rows, 'active') & ~flag(rows, 'release')
        self.cmd = -col(rows, 'yaw_w_ref_dps')
        self.ld = col(rows, 'lam_dot_hat_dps')
        self.freeze = first(self.tg, flag(rows, 'frozen'))
        hit = flag(rows, 'found')
        self.th = self.tg[hit]
        self.lam = col(rows, 'lam_meas_deg')[hit]
        self.lam_hat = col(rows, 'lam_hat_deg')[hit]
        self.frozen = flag(rows, 'frozen')[hit]
        self.est = self.ld[hit]
        self.rejected = int(flag(rows, 'rejected').sum())
        head_t = self.tg - self.exposure
        ok = flag(rows, 'att_valid', True) & (head_t >= 0) & (head_t <= self.t[-1])
        self.head_t, self.head = head_t[ok], col(rows, 'head_right_deg')[ok]
        if rows and rows[0].get('h7_frame_end_us'):
            self.head_end = col(rows, 'h7_frame_end_us')[ok]
        self.gaps = [(a, b) for a, b in zip(self.th, self.th[1:]) if b-a >= .055]
        # 不等间隔三点中心导数，首尾不做单边外推。
        self.deriv = np.full_like(self.th, np.nan)
        if len(self.th) >= 3:
            self.deriv[1:-1] = np.gradient(self.lam, self.th)[1:-1]
        else:
            self.notes.append('检出不足 3 帧，无法计算三点差分')
        self.go = self.end - self.th
        self.zem = self.zem_hat = np.full_like(self.th, np.nan)
        if self.impact:
            scale = self.args.vc * self.go**2 * np.pi / 180 * 100
            self.zem, self.zem_hat = scale * self.deriv, scale * self.est

    def load_area(self, detections):
        # 帧时刻是相对触发的整数微秒；不要用很远的最近邻填充缺测帧。
        lookup = {int(r['帧时刻us']): r for r in detections if r.get('帧时刻us')}
        frames = [lookup.get(round(t*1e6), {}) for t in self.th]
        area = np.array([float(r.get('测量面积_px') or 0) for r in frames])
        holes = np.array([float(r.get('补孔_px') or 0) for r in frames])
        self.distance = (339.2 / np.where(area > 0, area, np.nan))**(1/1.989)
        self.fit_mask = (self.th >= self.args.fit_start) & (self.go >= .04) & (holes > 0) & (area >= 30) & (area <= 260)
        self.fit = None
        if not self.impact:
            self.fit_mask[:] = False
        if self.impact and self.fit_mask.sum() >= 5:
            self.fit = np.polyfit(self.go[self.fit_mask], self.distance[self.fit_mask], 1)
        elif self.impact:
            self.notes.append('无匹配面积或有效点不足 5 个，不做距离拟合')

    def model(self):
        self.calc = np.full_like(self.t, np.nan)
        self.error = None
        if not len(self.tg) or self.start is None:
            return
        i = np.searchsorted(self.tg + .002, self.t, side='right') - 1
        ok = (i >= 0) & self.active[i] & (self.t >= self.start)
        lim = self.limit[np.searchsorted(self.tr, self.t[ok], side='right') - 1]
        self.calc[ok] = np.clip(self.args.kr * (self.cmd[i[ok]] - self.r[ok]), -lim, lim)
        # 忽略模式切换首拍；末拍若不足一个采样周期，用最后一个撞前值保持。
        m = self.guiding & (self.tr > self.start) & (self.tr <= self.t[-1]+np.median(np.diff(self.t)))
        err = self.yaw[m] - np.interp(self.tr[m], self.t, self.calc)
        if np.isfinite(err).any():
            self.error = float(np.nanmedian(np.abs(err)))

    @property
    def window(self):
        left = min(self.vision or self.tg[0], self.tg[0]) if len(self.tg) else 0.
        return max(0, left - .02), self.end * 1.018

    @property
    def events(self):
        return [(t, label, color) for t, label, color in [
            (self.vision, '视觉启动', GRAY), (self.enable, '允许导引', GREEN), (self.start, '首拍导引', BLUE),
            (self.full_yaw, '偏航满幅', RED), (self.freeze, '冻结', PURPLE), (self.impact, '冲击' + self.method, RED)
        ] if t is not None and t <= self.end]

    def summary(self):
        ok = np.isfinite(self.zem)
        return dict(record=self.name, source=self.input, n_rate=self.nrate, r_max_dps=self.rmax,
                    impact_s=self.impact, impact_g=self.impact_g, impact_method=self.method if self.impact else None,
                    first_guide_pwm_s=self.start, freeze_s=self.freeze, full_yaw_s=self.full_yaw,
                    sat_beats=int(self.sat.sum()), guide_beats=int(self.guiding.sum()), model_median_error_us=self.error,
                    initial_static_samples=self.cal_n, pre_end_s=float(self.t[-1]),
                    euler_end_deg=self.euler[:, -1].tolist() if self.euler is not None else None,
                    integral_end_deg=self.integrals[:, len(self.t)-1].tolist(), max_head_diff_deg=self.head_diff,
                    detections=len(self.th), rejected=self.rejected, los_alignment=self.score,
                    detection_gaps_s=self.gaps, area_fit_points=int(self.fit_mask.sum()),
                    area_fit_vc_r0=self.fit.tolist() if self.fit is not None else None,
                    zem_last_s=float(self.th[ok][-1]) if ok.any() else None,
                    zem_last_cm=float(self.zem[ok][-1]) if ok.any() else None, warnings=self.notes)


def style():
    fonts = ['Hiragino Sans GB', 'PingFang SC', 'Microsoft YaHei', 'SimHei', 'Noto Sans CJK SC',
             'Noto Sans CJK JP', 'Source Han Sans SC', 'WenQuanYi Zen Hei', 'Arial Unicode MS']
    available = {f.name for f in font_manager.fontManager.ttflist}
    font = next((f for f in fonts if f in available), None)
    if not font:
        raise ValueError('未检测到中文字体，请安装思源黑体或 Noto Sans CJK SC')
    # macOS 中文字体与西文字体只提供近似字重；仍保留缺字警告。
    logging.getLogger('matplotlib.font_manager').addFilter(
        lambda record: not record.getMessage().startswith('findfont: Failed to find font weight'))
    plt.rcParams.update({'font.family': ['DejaVu Sans', font], 'font.size': 9,
        'text.color': INK, 'axes.labelcolor': GRAY, 'axes.unicode_minus': False,
        'axes.edgecolor': '#bdcbd7', 'axes.spines.top': False, 'axes.axisbelow': True,
        'axes.titleweight': 600, 'axes.titlesize': 11, 'axes.titlepad': 10,
        'xtick.color': GRAY, 'ytick.color': GRAY, 'grid.color': GRID, 'grid.linewidth': .65,
        'legend.framealpha': .93, 'legend.edgecolor': GRID, 'legend.fontsize': 8, 'lines.linewidth': 1.7})


def header(fig, f, title, subtitle, gaps=True):
    fig.text(.065, .965, f'{f.name}   {title}', size=17, weight=600, va='top')
    status = f'冲击{f.method}   {f.impact:.3f} s   /   {f.impact_g:.1f} g' if f.impact else '未检出冲击  /  完整记录'
    fig.text(.935, .96, status, ha='right', va='top', color=RED, weight=600, size=11)
    fig.text(.065, .925, subtitle, color=GRAY, size=9.5)
    marks = [(t, s, c) for t, s, c in f.events if t != f.impact]
    for i, (t, label, color) in enumerate(marks):
        fig.text(.065+i*.136, .895, f'{label}  {t:.3f} s', color=color, weight=600, size=8.7)
    if gaps and f.gaps:
        fig.text(.935, .895, '浅黄区：检出间隔 ≥ 55 ms', ha='right', color='#906419', size=8.5)


def panel(ax, title, unit, f=None, bounds=None, gaps=True):
    ax.set_title(title, loc='left')
    ax.set_ylabel(unit)
    ax.grid(True)
    ax.axhline(0, color='#9eb0c1', lw=.85, zorder=1.6)
    if f:
        for t, _, color in f.events:
            ax.axvline(t, color=color, lw=1, ls='--', alpha=.75, zorder=1.8)
        if gaps:
            for a, b in f.gaps:
                ax.axvspan(a, b, color='#fff1b9', alpha=.5, lw=0, zorder=0)
    if bounds:
        ax.set_xlim(*bounds)
    ax.margins(y=.13)


def legend(ax, other=None, ncol=2, loc='best'):
    handles, labels = ax.get_legend_handles_labels()
    if other:
        h, l = other.get_legend_handles_labels()
        handles += h
        labels += l
    if labels:
        if other:
            # 双轴时把图例放在最上层，避免右轴曲线穿过图例文字。
            other.legend(handles, labels, ncol=ncol, loc='upper left' if loc == 'best' else loc)
        else:
            ax.legend(handles, labels, ncol=ncol, loc=loc)


def right_axis(ax, unit, color):
    other = ax.twinx()
    other.set_ylabel(unit, color=color)
    other.tick_params(axis='y', colors=color)
    other.margins(y=.15)
    return other


def missing(ax, msg):
    ax.text(.5, .5, msg, transform=ax.transAxes, ha='center', color=GRAY,
            bbox=dict(facecolor='white', edgecolor=GRID, pad=7))


def triple(size):
    fig = plt.figure(figsize=size)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.14, 1], hspace=.36, wspace=.30,
                          left=.065, right=.93, top=.827, bottom=.075)
    return fig, fig.add_subplot(gs[0, :]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])


def controls(ax, f, detail=False):
    if not len(f.tr):
        missing(ax, '无 PWM 快照')
        return
    for i, (series, color) in enumerate(zip(f.offset, CHANNELS)):
        label = f'CH{i+1}' + (f'  中立 {f.neutral[i,0]:.0f} µs' if detail else '')
        ax.step(f.tr, series, where='post', color=color, label=label, lw=1.45,
                marker=['o', 's', '^', 'D'][i] if detail else None, ms=2.8)
    ax.step(f.tr, f.request, where='post', color=PURPLE, ls=':', label='滚转请求')
    ax.step(f.tr, f.common, where='post', color=GREEN, ls='--', label='输出共模 R')
    for sign in (1, -1):
        ax.step(f.tr, sign*f.limit, where='post', color=RED, lw=.9, ls='--')
    legend(ax, ncol=3 if detail else 2)


def comparison(ax, refs, field, clock):
    for ref, color in zip(refs, REF_COLORS):
        if len(getattr(ref, clock)):
            t = getattr(ref, clock)
            m = (t >= ax.get_xlim()[0]) & (t <= ax.get_xlim()[1])
            ax.plot(t[m], getattr(ref, field)[m], color=color, lw=1.35, ls='--',
                    drawstyle='steps-post' if clock == 'tr' else 'default', label=ref.name)


def params(f):
    parts = []
    if f.nrate is not None and f.rmax is not None:
        parts.append(f'N_rate = {f.nrate:g}    r_max = {f.rmax:g} °/s')
    if f.guiding.any():
        parts.append(f'导引期单路触限 {f.sat.sum()}/{f.guiding.sum()} 拍')
    if f.error is not None:
        parts.append(f'参考模型 K_r = {f.args.kr:.4f}，延时假设 2 ms，绝对误差中位数 {f.error:.2f} µs')
    return '    /    '.join(parts) or '无导引期 PWM 数据'


def plot_yaw(f, refs):
    fig, a, b, c = triple((15.4, 10.9))
    header(fig, f, '偏航 PWM 输出曲线', params(f))
    panel(a, '01   偏航分量 YawR  /  右转为正', '偏航偏置 (µs)', f, f.window)
    comparison(a, refs[:3], 'yaw', 'tr')
    if np.isfinite(f.calc).any():
        a.plot(f.t, f.calc, color='#8b97a0', lw=1.3, label='参考模型  clip[K_r (r_cmd - r)]')
    if len(f.tr):
        a.step(f.tr, f.yaw, where='post', color=PURPLE, lw=2.6, label=f'{f.name}  PWM 分解')
        a.plot(f.tr[f.sat], f.yaw[f.sat], 'o', color=PURPLE, ms=4, mec='white', mew=.5, label='任一通道触限')
        a.secondary_yaxis('right', functions=(lambda x: x/15, lambda x: x*15)).set_ylabel('等效舵偏 (°，按 15 µs/°)')
    else:
        missing(a, '无 PWM 快照')
    legend(a, ncol=2)
    panel(b, '02   偏航角速度指令与响应', '角速度 (°/s)', f, f.window)
    comparison(b, refs[:2], 'r', 't')
    view = f.t >= f.window[0]
    peak = f.r[view][np.argmax(np.abs(f.r[view]))] if view.any() else 0.
    b.plot(f.t[view], f.r[view], color=INK, lw=2, label=f'实测 r = -gz，峰 {peak:+.1f} °/s')
    other = None
    if f.active.any():
        b.step(f.tg, np.where(f.active, f.cmd, np.nan), where='post', color=PURPLE, label='日志指令 r_cmd')
        other = right_axis(b, '视线角速率 (°/s)', GREEN)
        other.step(f.tg, np.where(f.active, f.ld, np.nan), where='post', ls='--', color=GREEN, label='机载视线角速率（右轴）')
    legend(b, other, ncol=1)
    panel(c, '03   触发后四路舵偏与滚转分量', '相对中立点偏置 (µs)', f, (0, f.window[1]), gaps=False)
    controls(c, f)
    for ax in (b, c):
        ax.set_xlabel('相对触发时间 (s)')
    return fig


def plot_angles(f):
    fig, axes = plt.subplots(3, 1, figsize=(14.4, 13))
    fig.subplots_adjust(left=.07, right=.95, top=.836, bottom=.067, hspace=.4)
    a, b, c = axes
    n = len(f.t)
    desc = f'分析末点 {f.t[-1]:.3f} s    /    静止校准 {f.cal_n} 样本'
    if f.euler is not None:
        desc += f'    /    初始仰角 {f.euler[1,0]:+.2f}°    滚转 {f.euler[0,0]:+.2f}°'
    if f.head_diff is not None:
        desc += f'    /    航向最大偏差 {f.head_diff:.2f}°'
    header(fig, f, '实飞三轴角度曲线', desc, gaps=False)
    panel(a, '01   姿态角  /  四元数解算与机载航向核对', '欧拉角 (°)', f, (0, f.end), gaps=False)
    panel(b, '02   机体三轴积分角与机载相对滚转角', '积分角 (°)', f, (0, f.end), gaps=False)
    panel(c, '03   触发后完整记录  /  浅蓝区为冲击前窗口', '积分角 (°)', bounds=(0, f.full[-1]))
    for ax in (a, b):
        ax.axhspan(-2, 2, color='#daf5df', alpha=.65, zorder=0)
    if f.impact:
        c.axvspan(0, f.impact, color='#e7f0fa', zorder=0)
        c.axvline(f.impact, color=RED, lw=1, ls='--', label=f'冲击 {f.impact:.3f} s')
    for i, color in enumerate((BLUE, ORANGE, GREEN)):
        if f.euler is not None:
            name = ['Roll 滚转', 'Pitch 抬头', 'Yaw 右偏'][i]
            a.plot(f.t, f.euler[i], color=color, label=f'{name}  {f.euler[i,-1]:+.2f}°')
        for ax, time in ((b, f.t), (c, f.full)):
            y = f.integrals[i, :len(time)]
            ax.plot(time, y, color=color, label=f'{"XYZ"[i]}  {y[-1]:+.2f}°')
    if len(f.head):
        a.plot(f.head_t, f.head, 'o', color='#125549', mfc='white', ms=3.6, label='机载航向')
    if f.euler is None:
        missing(a, '静止段不足，未解算四元数姿态')
    if len(f.tr):
        b.plot(f.ts, f.roll, '--o', color=PURPLE, ms=2, markevery=max(1, len(f.tr)//32), label=f'机载滚转  {f.roll[-1]:+.2f}°')
    for ax in axes:
        legend(ax)
    c.set_xlabel('相对触发时间 (s)')
    fig.text(.07, .018, '图例数值为各窗口末值。积分角未扣零偏，不能当作欧拉角；绿色带为 ±2°。机体系约定：+X 前、+Y 左、+Z 上。', color=GRAY)
    return fig


def plot_zem(f, refs):
    fig, a, b, c = triple((15.4, 10.8))
    vc = f.args.vc
    ok = np.isfinite(f.zem)
    desc = f'ZEM = Vc × 剩余时间² × 视线角速率（rad/s）    /    假设 Vc = {vc:g} m/s，非实测落点'
    if ok.any():
        desc += f'    /    差分末点 {f.th[ok][-1]:.3f} s：{f.zem[ok][-1]:+.1f} cm'
    header(fig, f, '零控脱靶量（ZEM）与历史对比' if refs else '零控脱靶量（ZEM）', desc)
    left = max(0, f.th[0]-.04) if len(f.th) else f.window[0]
    panel(a, '01   水平 ZEM  /  视线角差分与机载估计', '估算脱靶量 (cm)', f, (left, f.window[1]))
    panel(b, '02   各镖按剩余时间对齐', '估算脱靶量 (cm)')
    panel(c, '03   面积反算距离与末段拟合', '面积估距 (m)')
    for ax in (b, c):
        ax.set_xlabel('剩余时间 (s)    向右接近冲击')
    if not f.impact:
        for ax in (a, b, c):
            missing(ax, '冲击时间未知，请用 --impact 指定')
        return fig
    valid_refs = [ref for ref in refs if np.isfinite(ref.zem).any()]
    comparison(a, valid_refs[:1], 'zem', 'th')
    if f.fit is not None and f.fit[0] > 0:
        a.fill_between(f.th, f.zem*f.fit[0]/vc, f.zem*18/vc, color=PURPLE, alpha=.13,
                       label=f'速度敏感带：拟合 {f.fit[0]:.2f} 与参考 18 m/s')
    if len(f.th):
        a.plot(f.th, f.zem_hat, 's--', color='#245880', ms=3, label='机载视线角速率估算')
    if ok.any():
        a.plot(f.th, f.zem, 'o-', color=PURPLE, mfc='white', mew=1.5, ms=4, lw=2.4, label=f'{f.name}  三点差分估算')
    else:
        missing(a, '不足 3 个检出点，无法差分')
    legend(a)
    for i, ref in enumerate([*valid_refs, f]):
        z = ref.zem[np.isfinite(ref.zem)]
        if len(z):
            label = f'{ref.name}   {z[-1]:+.1f} cm'
            if ref is f:
                b.plot(f.go, f.zem, 'o-', color=PURPLE, label=label, lw=2.5, ms=3)
            else:
                b.plot(ref.go, ref.zem, '--', color=REF_COLORS[i], label=label, lw=1.5)
    if not ok.any():
        missing(b, '本镖无有效差分点')
    legend(b, ncol=1)
    b.set_xlim(max([.1] + [ref.go.max() for ref in [*valid_refs, f] if len(ref.go)])*1.03, 0)
    if np.isfinite(f.distance).any():
        m = f.fit_mask
        c.scatter(f.go[~m], f.distance[~m], color='#a8b6c1', s=20, label='未选入点')
        c.scatter(f.go[m], f.distance[m], color=PURPLE, s=24, label=f'候选点 n={m.sum()}')
        x = np.array([0, f.go.max()*1.03])
        c.plot(x, vc*x, ':', color=GRAY, label=f'参考速度 {vc:g} m/s')
        if f.fit is not None:
            c.plot(x, np.polyval(f.fit, x), '--', color=PURPLE, label=f'拟合 {f.fit[0]:.2f} m/s，截距 {f.fit[1]:+.2f} m')
        else:
            missing(c, '候选点不足 5 个，跳过拟合')
        c.set_xlim(x[1], 0)
        legend(c, ncol=1)
    else:
        missing(c, '无匹配的 DETECT.CSV 面积数据')
    return fig


def plot_control(f):
    fig, axes = plt.subplots(5, 1, sharex=True, figsize=(15.5, 20.8))
    fig.subplots_adjust(left=.065, right=.928, top=.85, bottom=.05, hspace=.31)
    header(fig, f, '控制链路与视线角速率', params(f))
    a, b, c, d, e = axes
    panel(a, '01   四路 PWM 相对中立点偏置', '偏置 (µs)', f, f.window)
    controls(a, f, detail=True)
    colors = [GREEN, BLUE, RED]
    panel(b, '02   三轴角速度与偏航参考指令', '角速度 (°/s)', f, f.window)
    visible = f.t >= f.window[0]
    for rate, color, name in zip(f.rates, colors, ['滚转 gx', '抬头 -gy', '右偏 -gz']):
        b.plot(f.t[visible], rate[visible], color=color, label=name)
    if len(f.tr):
        b.plot(f.ts, f.filtered, '--', lw=1.1, color='#69a14f', label='机载滚转滤波')
    cmd = np.where(f.active, f.cmd, np.nan)
    if f.active.any():
        b.step(f.tg, cmd, where='post', ls=':', color=ORANGE, label='导引指令 r_cmd')
    legend(b, ncol=3)
    panel(c, '03   偏航角速度跟踪与舵量', '右偏角速度 (°/s)', f, f.window)
    c.plot(f.t[visible], f.r[visible], color=BLUE, label='实测角速度 r')
    if f.active.any():
        c.step(f.tg, cmd, where='post', ls='--', color=ORANGE, label='导引指令 r_cmd')
    other = None
    if len(f.tr):
        other = right_axis(c, '偏航分量 (µs)', PURPLE)
        other.step(f.tr, f.yaw, where='post', color=PURPLE, marker='.', label='偏航输出 YawR（右轴）')
        other.step(f.tr, f.limit-np.abs(f.common)-np.abs(f.pitch), where='post', color=GRAY,
                   lw=1.15, ls='-.', label='偏航可用幅度（右轴）')
        if np.isfinite(f.calc).any():
            other.plot(f.t, f.calc, ':', color='#c94286', label='参考模型（右轴）')
    c.margins(y=.24)
    if other:
        other.margins(y=.24)
    legend(c, other, loc='lower center')
    panel(d, '04   三轴角加速度  /  对称高斯平滑后差分，σ = 6.5 ms', '角加速度 (°/s²)', f, f.window)
    for rate, color, name in zip(f.rates, colors, ['滚转', '抬头', '右偏']):
        deriv = smooth_diff(f.t, rate)
        view = deriv[visible]
        if len(view):
            d.plot(f.t[visible], view, color=color, label=f'{name}  [{view.min():+.0f}, {view.max():+.0f}]')
    if len(f.tr):
        d.plot(f.ts, f.acc_f, '--.', lw=1.1, color='#336339', label='机载滚转加速度')
    legend(d)
    detail = f'检出 {len(f.th)} 帧，拒收 {f.rejected} 帧'
    if f.score:
        detail += f"，未冻结段 RMSE {f.score['rmse_dps']:.2f} °/s"
        if f.score['lag_ms'] is not None:
            detail += f"，拟合滞后 {f.score['lag_ms']:.1f} ms"
    panel(e, '05   水平视线角速率与视线角  /  '+detail, '角速率 (°/s)', f, f.window)
    if len(f.th):
        e.plot(f.th, f.deriv, 'o-', color=INK, ms=3.5, mfc='white', label='视线角三点差分')
        e.plot(f.th, f.est, 's-', color=ORANGE, ms=3, label='机载角速率估计')
        if f.frozen.any():
            e.plot(f.th[f.frozen], f.est[f.frozen], 'D--', color=PURPLE, ms=4, label='冻结段')
        twin = right_axis(e, '视线角 (°)', GREEN)
        twin.plot(f.th, f.lam, '.-', color=GREEN, lw=1, label='观测视线角（右轴）')
        twin.plot(f.th, f.lam_hat, '--', color='#66b8ab', lw=1.25, label='滤波视线角（右轴）')
        legend(e, twin)
    else:
        missing(e, '无检出帧')
    e.set_xlabel('相对触发时间 (s)')
    return fig


def rec_path(value, base=OUTPUTS):
    path = Path(value).expanduser()
    if re.fullmatch(r'(?:REC)?\d+', value, re.I) and not path.is_dir():
        name = f'REC{int(value.upper().removeprefix("REC")):05d}'
        path = base/name if (base/name).is_dir() else OUTPUTS/name
    if not path.exists():
        raise ValueError(f'找不到记录：{path}')
    if path.name.upper() == 'IMU.DLG':
        path = path.parent
    if path.name.lower() in ('source', 'decoded'):
        path = path.parent
    if not path.is_dir():
        raise ValueError(f'记录目录不存在：{path}')
    return path.resolve()


def inventory(base):
    if not base.is_dir():
        return {}
    return {int(p.name[3:]): p for p in base.iterdir() if re.fullmatch(r'REC\d+', p.name, re.I)
            and any((p/name).is_file() for name in ['IMU.DLG', 'source/IMU.DLG', 'decoded/imu.csv'])}


def references(f, args):
    if args.compare == 'none':
        return []
    auto = args.compare == 'auto'
    if auto:
        if not re.fullmatch(r'REC\d+', f.name, re.I):
            return []
        candidates = inventory(OUTPUTS) | inventory(f.root.parent)
        paths = [candidates[k] for k in sorted(candidates, reverse=True) if k < int(f.name[3:])]
    else:
        paths = [rec_path(s.strip(), f.root.parent) for s in args.compare.split(',')]
    refs = []
    for path in paths:
        if path.name == f.name or any(r.name == path.name for r in refs):
            continue
        try:
            ref = Flight(path, args, reference=True)
            if not auto or (ref.impact and len(ref.th) >= 3):
                refs.append(ref)
        except (OSError, ValueError, KeyError) as err:
            if not auto:
                raise
            f.notes.append(f'跳过对比 {path.name}: {err}')
        if len(refs) == 5:
            break
    return refs


def render(root, args, out):
    f = Flight(root, args)
    refs = references(f, args)
    summary = f.summary()
    summary['references'] = [r.name for r in refs]
    summary['reference_sources'] = {r.name: r.input for r in refs}
    summary['settings'] = {k: getattr(args, k) for k in ('after', 'threshold', 'vc', 'kr', 'fit_start', 'dpi')}
    summary['images'] = []
    out.mkdir(parents=True, exist_ok=True)
    # 四张图都完成后再替换本工具的上一次输出，不覆盖 REC 根目录手绘图。
    with TemporaryDirectory(dir=out) as tmp:
        for name, fn, params_ in [('三轴角度曲线', plot_angles, (f,)), ('偏航PWM输出曲线', plot_yaw, (f, refs)),
                                  ('零控脱靶量曲线', plot_zem, (f, refs)), ('控制与视线角速率', plot_control, (f,))]:
            filename = f'{f.name}_{name}.png'
            fig = fn(*params_)
            fig.savefig(Path(tmp)/filename, dpi=args.dpi, facecolor='white')
            plt.close(fig)
            summary['images'].append(filename)
        meta = f'{f.name}_summary.json'
        (Path(tmp)/meta).write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False)+'\n', encoding='utf-8')
        for name in [*summary['images'], meta]:
            (Path(tmp)/name).replace(out/name)
    print(f'{f.name}  冲击(s): {f.impact}  检出: {len(f.th)}  单路触限: {f.sat.sum()}/{f.guiding.sum()}  对比: {", ".join(summary["references"]) or "无"}')
    for note in f.notes:
        print('  注意：'+note)
    print('  4 张 PNG 和 JSON：', out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument('records', nargs='*', help='编号、REC 目录、source、decoded 或 IMU.DLG，可传多个；省略选 outputs 最大编号')
    p.add_argument('--compare', default='auto', help='自动选前五镖；none 关闭；或按优先级填 71,73,64,62,60')
    p.add_argument('--out', type=Path, help='单镖输出目录；多镖时按 REC 名建子目录')
    p.add_argument('--impact', type=float, help='手动指定本镖冲击时刻 (s)，仅限单镖')
    p.add_argument('--after', type=float, default=1.2, help='此时刻后开始查找冲击 (s)')
    p.add_argument('--threshold', type=float, default=3., help='冲击加速度合量阈值 (g)')
    p.add_argument('--vc', type=float, default=14., help='ZEM 统一假设接近速度 (m/s)')
    p.add_argument('--kr', type=float, default=K_R, help='偏航参考模型增益，单位 µs/(°/s)')
    p.add_argument('--fit-start', type=float, default=1.45, help='面积测距拟合起点 (s)')
    p.add_argument('--dpi', type=int, default=200, help='图片分辨率，快速预览可用 100')
    args = p.parse_args()
    if args.impact is not None and (len(args.records)>1 or not math.isfinite(args.impact) or args.impact <= 0):
        p.error('--impact 必须是正数且只用于单镖')
    if not all(math.isfinite(x) and x>0 for x in [args.threshold, args.vc, args.kr, args.dpi]) or not all(
            math.isfinite(x) and x>=0 for x in [args.after, args.fit_start]):
        p.error('阈值、速度、增益与 DPI 须为正数，起始时间须为非负数')
    if args.compare.count(',') >= 5 or not all(x.strip() for x in args.compare.split(',')):
        p.error('--compare 最多五镖，使用英文逗号分隔')
    if not args.records:
        local = inventory(OUTPUTS)
        if not local:
            p.error('outputs 中没有记录，请传入 TF 卡的 REC 目录')
        args.records = [str(local[max(local)])]
    try:
        style()
    except ValueError as err:
        p.error(str(err))
    failed = False
    for value in args.records:
        try:
            root = rec_path(value)
            out = OUTPUTS/root.name/'plots' if not args.out else args.out/(root.name if len(args.records)>1 else '')
            render(root, args, out.resolve())
        except (ValueError, OSError, KeyError, ImportError, csv.Error) as err:
            print(f'{value} 出图失败：{err}', file=sys.stderr)
            failed = True
    return int(failed)


if __name__ == '__main__':
    sys.exit(main())
