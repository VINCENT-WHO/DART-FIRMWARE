"""四通道 PWM 台架调试界面；仅连接带手动隔离标记的 F103 调试固件。"""

import argparse
import json
from pathlib import Path
import queue
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from pwm_debug import DEFAULT_PULSES, MAX_US, MIN_US, DebugWorker


def validate_profile(data):
    """Validate the complete file before changing any UI field."""
    if not isinstance(data, dict) or data.get("format") != "dart-pwm-neutral-v1":
        raise ValueError("不是本界面保存的标定文件")
    channels = data.get("channels")
    if not isinstance(channels, list) or len(channels) != 4:
        raise ValueError("标定文件必须包含四个通道")
    result = []
    for index, channel in enumerate(channels, 1):
        if not isinstance(channel, dict) or type(channel.get("channel")) is not int or channel["channel"] != index:
            raise ValueError("通道必须按 CH1～CH4 排列")
        neutral = channel.get("neutral_us")
        label = channel.get("label")
        if type(neutral) is not int or not MIN_US <= neutral <= MAX_US:
            raise ValueError("中立点必须是 1000～2000 µs 的整数")
        if not isinstance(label, str) or len(label) > 64 or any(ord(c) < 32 for c in label):
            raise ValueError("通道备注最多 64 字，且不能包含换行或控制字符")
        result.append((label, neutral))
    return result


class PwmDebugApp:
    def __init__(self, root, port=None, simulate=False):
        self.root = root
        self.simulate = simulate
        self.events = queue.Queue()
        self.worker = None
        self.ready = False
        self.output_on = False
        self.closing = False
        self.updating = False
        self.profile_changed = False
        self.targets = list(DEFAULT_PULSES)
        self.port = tk.StringVar(value=port or "")
        self.step = tk.StringVar(value="5")
        self.connection_text = tk.StringVar(value="离线模拟" if simulate else "未连接")
        self.output_text = tk.StringVar(value="输出未开启")
        self.hint = tk.StringVar(value="连接后读取板端当前值；点击「开启输出」后，拖动滑块或按 ± 实时调节。")
        self.values = [tk.StringVar(value=str(v)) for v in self.targets]
        self.scales = [tk.DoubleVar(value=v) for v in self.targets]
        self.applied = [tk.StringVar(value="—") for _ in range(4)]
        self.labels = [tk.StringVar() for _ in range(4)]
        self.neutrals = [tk.IntVar(value=v) for v in DEFAULT_PULSES]
        self.neutral_text = [tk.StringVar(value=f"{v} µs") for v in DEFAULT_PULSES]
        self._build()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self.poll)

    def _build(self):
        root = self.root
        root.title("DART · PWM 调试" + (" · 离线模拟" if self.simulate else ""))
        root.geometry("1180x760")
        root.minsize(1080, 700)
        root.configure(background="#eef3f5")
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure(".", font=("Microsoft YaHei UI", 10), background="#eef3f5")
        style.configure("TButton", padding=(10, 7))
        style.configure("Title.TLabel", font=("Microsoft YaHei UI", 22, "bold"), foreground="#12363f")
        style.configure("Muted.TLabel", foreground="#526773")
        style.configure("Status.TLabel", foreground="#096c65", font=("Microsoft YaHei UI", 11, "bold"))
        style.configure("Value.TLabel", foreground="#096c65", font=("Consolas", 15, "bold"))
        style.configure("Accent.TButton", foreground="white", background="#087f74")
        style.map("Accent.TButton", background=[("active", "#096c65"), ("disabled", "#abb9bb")])
        style.configure("Stop.TButton", foreground="#a82828", font=("Microsoft YaHei UI", 10, "bold"))
        page = ttk.Frame(root, padding=22)
        page.pack(fill="both", expand=True)
        heading = ttk.Frame(page)
        heading.pack(fill="x")
        ttk.Label(heading, text="PWM 通道调试", style="Title.TLabel").pack(side="left")
        ttk.Label(heading, textvariable=self.connection_text, style="Status.TLabel").pack(side="right")
        ttk.Label(page, text="四路独立调节  ·  通道对应关系  ·  中立点记录", style="Muted.TLabel").pack(anchor="w", pady=(3, 18))

        toolbar = ttk.Frame(page)
        toolbar.pack(fill="x")
        ttk.Label(toolbar, text="串口").pack(side="left", padx=(0, 8))
        self.port_box = ttk.Combobox(toolbar, textvariable=self.port, width=13)
        self.port_box.pack(side="left")
        self.refresh_button = ttk.Button(toolbar, text="刷新", command=self.refresh_ports)
        self.refresh_button.pack(side="left", padx=6)
        self.connect_button = ttk.Button(toolbar, text="连接模拟器" if self.simulate else "连接", command=self.connect)
        self.connect_button.pack(side="left")
        self.disconnect_button = ttk.Button(toolbar, text="断开", command=self.disconnect, state="disabled")
        self.disconnect_button.pack(side="left", padx=6)
        ttk.Label(toolbar, text="115200 baud  /  50 Hz  /  1000–2000 µs", style="Muted.TLabel").pack(side="right")
        if self.simulate:
            self.port_box.configure(state="disabled")
            self.refresh_button.configure(state="disabled")

        controls = ttk.Frame(page)
        controls.pack(fill="x", pady=(15, 12))
        self.enable_button = ttk.Button(controls, text="开启输出", style="Accent.TButton", command=self.enable, state="disabled")
        self.enable_button.pack(side="left")
        self.stop_button = ttk.Button(controls, text="关闭输出", style="Stop.TButton", command=self.disable, state="disabled")
        self.stop_button.pack(side="left", padx=8)
        ttk.Button(controls, text="全部回中", command=self.all_neutral).pack(side="left")
        ttk.Label(controls, textvariable=self.output_text, style="Status.TLabel").pack(side="left", padx=14)
        ttk.Label(controls, text="± 步长（µs）").pack(side="left", padx=(12, 5))
        self.step_box = ttk.Spinbox(controls, from_=1, to=100, increment=1, width=5, textvariable=self.step)
        self.step_box.pack(side="left")
        ttk.Separator(page).pack(fill="x", pady=(0, 6))

        grid = ttk.Frame(page)
        grid.pack(fill="x")
        grid.columnconfigure(2, weight=1)
        for col, text in enumerate(("通道 / 引脚", "对应位置（可填写）", "滑块 · 1 µs 分辨率", "目标 PWM / µs", "已确认 / µs", "中立点")):
            ttk.Label(grid, text=text, style="Muted.TLabel").grid(row=0, column=col, sticky="w", padx=7, pady=8)
        for i in range(4):
            row = i + 1
            ttk.Label(grid, text=f"CH{i + 1}  /  PA{i}", font=("Microsoft YaHei UI", 11, "bold")).grid(row=row, column=0, sticky="w", padx=7, pady=18)
            ttk.Entry(grid, textvariable=self.labels[i], width=13).grid(row=row, column=1, padx=7)
            scale = ttk.Scale(grid, from_=MIN_US, to=MAX_US, variable=self.scales[i], command=lambda value, ch=i: self.slide(ch, value))
            scale.grid(row=row, column=2, sticky="ew", padx=12)
            scale.bind("<Left>", lambda event, ch=i: self.nudge(ch, -1) or "break")
            scale.bind("<Right>", lambda event, ch=i: self.nudge(ch, 1) or "break")
            edit = ttk.Frame(grid)
            edit.grid(row=row, column=3, padx=6)
            ttk.Button(edit, text="−", width=2, command=lambda ch=i: self.nudge(ch, -1)).pack(side="left")
            entry = ttk.Entry(edit, textvariable=self.values[i], width=6, justify="center", font=("Consolas", 13))
            entry.pack(side="left", padx=4)
            entry.bind("<Return>", lambda event, ch=i: self.commit_value(ch))
            entry.bind("<FocusOut>", lambda event, ch=i: self.commit_value(ch))
            ttk.Button(edit, text="+", width=2, command=lambda ch=i: self.nudge(ch, 1)).pack(side="left")
            ttk.Label(grid, textvariable=self.applied[i], style="Value.TLabel", width=6).grid(row=row, column=4, padx=7)
            neutral = ttk.Frame(grid)
            neutral.grid(row=row, column=5, sticky="w", padx=7)
            ttk.Label(neutral, textvariable=self.neutral_text[i], width=8).pack(side="left")
            ttk.Button(neutral, text="记为中立", command=lambda ch=i: self.remember_neutral(ch)).pack(side="left", padx=(0, 4))
            ttk.Button(neutral, text="回中", command=lambda ch=i: self.set_target(ch, self.neutrals[ch].get())).pack(side="left")

        ttk.Separator(page).pack(fill="x", pady=8)
        footer = ttk.Frame(page)
        footer.pack(fill="x", pady=(4, 8))
        ttk.Label(footer, text="中立点仅保存到标定文件；「已确认」为串口应答值。", style="Muted.TLabel").pack(side="left")
        ttk.Button(footer, text="载入标定", command=self.load_profile).pack(side="right")
        ttk.Button(footer, text="保存标定", command=self.save_profile).pack(side="right", padx=8)
        ttk.Label(page, textvariable=self.hint, wraplength=1080, style="Muted.TLabel").pack(anchor="w", pady=(0, 10))
        ttk.Label(page, text="通信记录", style="Muted.TLabel").pack(anchor="w")
        self.log_box = tk.Text(page, height=6, background="#102c36", foreground="#d6e6e9", insertbackground="white", relief="flat", font=("Consolas", 10), state="disabled", padx=10, pady=8)
        self.log_box.pack(fill="both", expand=True, pady=(5, 0))
        self.log("离线模拟：不会打开串口。" if self.simulate else "等待连接 F103 调试固件。连接前不会发送串口命令。")

    def log(self, text):
        self.log_box.configure(state="normal")
        self.log_box.insert("end", str(text) + "\n")
        lines = int(self.log_box.index("end-1c").split(".")[0])
        if lines > 220:
            self.log_box.delete("1.0", f"{lines - 200}.0")
        self.log_box.see("end")
        self.log_box.configure(state="disabled")

    def refresh_ports(self):
        if self.simulate:
            self.port.set("SIMULATOR")
            return
        try:
            from serial.tools import list_ports
            ports = sorted(list_ports.comports(), key=lambda item: item.device)
            self.port_box.configure(values=[item.device for item in ports])
            if not self.port.get() and ports:
                preferred = next((item for item in ports if (item.vid, item.pid) == (0x2E3C, 0x5021)), ports[0])
                self.port.set(preferred.device)
        except ImportError:
            self.hint.set("缺少 pyserial：请运行 python -m pip install -r requirements.txt")

    def send_targets(self):
        if self.worker and self.ready and not self.closing:
            try:
                self.worker.set_targets(self.targets)
            except RuntimeError:
                # A disconnect can finish between a Tk event and queue polling.
                self.ready = False

    def set_target(self, channel, pulse):
        pulse = min(MAX_US, max(MIN_US, int(pulse)))
        self.targets[channel] = pulse
        self.updating = True
        self.values[channel].set(str(pulse))
        self.scales[channel].set(pulse)
        self.updating = False
        self.send_targets()

    def slide(self, channel, value):
        if not self.updating:
            self.set_target(channel, round(float(value)))

    def commit_value(self, channel):
        try:
            pulse = int(self.values[channel].get())
            if not MIN_US <= pulse <= MAX_US:
                raise ValueError
        except ValueError:
            self.values[channel].set(str(self.targets[channel]))
            self.hint.set("PWM 请输入 1000～2000 的整数，按回车确认。")
            return False
        self.set_target(channel, pulse)
        return True

    def nudge(self, channel, direction):
        try:
            step = int(self.step.get())
            if not 1 <= step <= 100:
                raise ValueError
        except ValueError:
            self.hint.set("± 步长请输入 1～100 µs 的整数。")
            return
        if self.commit_value(channel):
            self.set_target(channel, self.targets[channel] + direction * step)

    def remember_neutral(self, channel):
        if self.commit_value(channel):
            self.profile_changed = True
            self.neutrals[channel].set(self.targets[channel])
            self.neutral_text[channel].set(f"{self.targets[channel]} µs")
            self.hint.set(f"已记录 CH{channel + 1} 中立点 {self.targets[channel]} µs；点击「保存标定」写入文件。")

    def all_neutral(self):
        self.updating = True
        for i in range(4):
            self.targets[i] = self.neutrals[i].get()
            self.values[i].set(str(self.targets[i]))
            self.scales[i].set(self.targets[i])
        self.updating = False
        self.send_targets()

    def connect(self):
        if self.worker:
            return
        port = self.port.get().strip()
        if not port:
            self.hint.set("请选择或输入串口号。")
            return
        self.ready = False
        self.connection_text.set("正在检查调试固件…")
        for value in self.applied:
            value.set("—")
        self.connect_button.configure(state="disabled")
        self.port_box.configure(state="disabled")
        self.refresh_button.configure(state="disabled")
        self.disconnect_button.configure(state="normal")
        self.worker = DebugWorker(port, self.events, simulate=self.simulate)
        self.worker.heartbeat()
        self.worker.start()

    def enable(self):
        if not self.ready or not self.worker:
            return
        if not all(self.commit_value(i) for i in range(4)):
            return
        self.enable_button.configure(state="disabled")
        self.output_text.set("正在开启…")
        try:
            self.worker.enable()
        except RuntimeError:
            self.ready = False

    def disable(self):
        if self.worker and self.ready:
            self.worker.disable()
            self.output_text.set("正在关闭…")

    def disconnect(self):
        if self.worker:
            self.ready = False
            self.worker.shutdown()
            self.connection_text.set("正在断开…")
            self.enable_button.configure(state="disabled")
            self.stop_button.configure(state="disabled")
            self.disconnect_button.configure(state="disabled")

    def close(self):
        self.closing = True
        if self.worker:
            self.disconnect()
            self.hint.set("正在关闭 PWM 并释放串口…")
        else:
            self.root.destroy()

    def poll(self):
        if self.worker and not self.closing:
            self.worker.heartbeat()
        for _ in range(100):
            try:
                kind, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "log":
                self.log(payload)
            elif kind == "ready":
                if self.closing or not self.worker:
                    continue
                self.targets = list(payload["pulses"])
                self.updating = True
                for i, value in enumerate(self.targets):
                    self.values[i].set(str(value))
                    self.scales[i].set(value)
                    self.applied[i].set(str(value))
                    if not self.profile_changed:
                        self.neutrals[i].set(value)
                        self.neutral_text[i].set(f"{value} µs")
                self.updating = False
                self.ready = True
                self.connection_text.set("模拟器已连接" if self.simulate else f"{self.port.get()} · DEBUG")
                self.output_text.set("输出已关闭")
                self.enable_button.configure(state="normal")
                self.stop_button.configure(state="normal")
                self.hint.set("已读取当前四路脉宽。点击「开启输出」后四路同时输出；关闭时调节只预置脉宽。")
            elif kind == "applied":
                self.applied[payload["channel"] - 1].set(str(payload["pulse"]))
            elif kind == "output":
                self.output_on = bool(payload)
                self.output_text.set("输出中 · 实时调节" if payload else "输出已关闭")
                self.enable_button.configure(state="normal" if self.ready and not payload else "disabled")
            elif kind == "error":
                self.ready = False
                self.connection_text.set("连接异常 / 已拒绝")
                self.enable_button.configure(state="disabled")
                self.hint.set(str(payload))
                self.log("错误：" + str(payload))
            elif kind == "closed":
                self.ready = False
                self.worker = None
                self.output_on = False
                self.output_text.set("未连接 · 输出未监测")
                self.connection_text.set("离线模拟" if self.simulate else "未连接")
                for value in self.applied:
                    value.set("—")
                self.enable_button.configure(state="disabled")
                self.stop_button.configure(state="disabled")
                self.disconnect_button.configure(state="disabled")
                self.connect_button.configure(state="normal")
                self.port_box.configure(state="disabled" if self.simulate else "normal")
                self.refresh_button.configure(state="disabled" if self.simulate else "normal")
                if self.closing:
                    self.root.destroy()
                    return
        self.root.after(50, self.poll)

    def save_profile(self):
        data = {"format": "dart-pwm-neutral-v1", "channels": [
            {"channel": i + 1, "pin": f"PA{i}", "label": self.labels[i].get(), "neutral_us": self.neutrals[i].get()}
            for i in range(4)
        ]}
        try:
            validate_profile(data)
            path = filedialog.asksaveasfilename(parent=self.root, title="保存通道与中立点", defaultextension=".json", initialfile="pwm_neutral.json", filetypes=[("标定文件", "*.json")])
            if path:
                Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                self.hint.set(f"已保存：{path}")
        except (OSError, ValueError) as exc:
            messagebox.showerror("保存失败", str(exc), parent=self.root)

    def load_profile(self):
        path = filedialog.askopenfilename(parent=self.root, title="载入通道与中立点", filetypes=[("标定文件", "*.json")])
        if not path:
            return
        try:
            channels = validate_profile(json.loads(Path(path).read_text(encoding="utf-8-sig")))
            for i, (label, neutral) in enumerate(channels):
                self.labels[i].set(label)
                self.neutrals[i].set(neutral)
                self.neutral_text[i].set(f"{neutral} µs")
            self.profile_changed = True
            self.hint.set("已载入备注和中立点，当前 PWM 保持原值；点击「回中」或「全部回中」应用。")
        except (OSError, ValueError) as exc:
            messagebox.showerror("载入失败", str(exc), parent=self.root)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="预选串口，如 COM6；启动后手动点击连接")
    parser.add_argument("--simulate", action="store_true", help="离线模拟界面及串口应答，不访问硬件")
    args = parser.parse_args()
    root = tk.Tk()
    PwmDebugApp(root, port=args.port, simulate=args.simulate)
    root.mainloop()


if __name__ == "__main__":
    main()
