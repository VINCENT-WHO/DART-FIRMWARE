"""四通道 PWM 台架调试界面；仅连接带手动隔离标记的 F103 调试固件。"""

import argparse
import json
from pathlib import Path
import queue
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from pwm_debug import DEFAULT_PULSES, MAX_US, MIN_US, SERVO_PINS, SIMULATED_NEUTRALS, DebugWorker
from pwm_visual_theme import ACCENT, CANVAS, FONT, INK, LINE, MINT, MUTED, PAPER, install_theme


def label(parent, text="", *, variable=None, size=10, color=INK, bold=False, **options):
    return tk.Label(parent, text=text, textvariable=variable, font=(FONT, size, "bold" if bold else "normal"),
                    bg=parent.cget("bg"), fg=color, anchor="w", padx=0, pady=0, **options)


class ChannelCard(tk.Frame):
    """A rounded surface around native, keyboard-accessible controls."""
    def __init__(self, parent):
        super().__init__(parent, bg=CANVAS)
        surface = tk.Canvas(self, bg=CANVAS, highlightthickness=0, takefocus=0)
        surface.place(x=0, y=0, relwidth=1, relheight=1)
        surface.bind("<Configure>", self._draw)
        self.body = tk.Frame(self, bg=PAPER)
        self.body.pack(fill="both", expand=True, padx=19, pady=13)

    @staticmethod
    def _draw(event):
        w, h, r = event.width - 1, event.height - 1, 15
        surface = event.widget
        surface.delete("edge")
        surface.create_polygon(r, 1, r, 1, w-r, 1, w-r, 1, w, 1, w, r, w, r,
                               w, h-r, w, h-r, w, h, w-r, h, w-r, h, r, h, r, h,
                               1, h, 1, h-r, 1, h-r, 1, r, 1, r, 1, 1,
                               smooth=True, splinesteps=12, fill=PAPER, outline=LINE, tags="edge")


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
        self.targets = list(SIMULATED_NEUTRALS if simulate else DEFAULT_PULSES)
        self.port = tk.StringVar(value=port or "")
        self.step = tk.StringVar(value="5")
        self.connection_text = tk.StringVar(value="离线模拟" if simulate else "未连接")
        self.output_text = tk.StringVar(value="输出未开启")
        self.hint = tk.StringVar(value="连接后读取板端当前值；点击「开启输出」后，拖动滑块或按 ± 实时调节。")
        self.values = [tk.StringVar(value=str(v)) for v in self.targets]
        self.scales = [tk.DoubleVar(value=v) for v in self.targets]
        self.applied = [tk.StringVar(value="—") for _ in range(4)]
        self.labels = [tk.StringVar(value=pos) for pos in ("左上", "左下", "右下", "右上")]
        self.neutrals = [tk.IntVar(value=v) for v in self.targets]
        self.neutral_text = [tk.StringVar(value=f"{v} µs") for v in self.targets]
        self._build()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self.poll)

    def _build(self):
        root = self.root
        root.title("DART · PWM 调试" + (" · 离线模拟" if self.simulate else ""))
        initial_width = min(1200, root.winfo_screenwidth() - 32)
        initial_height = min(720, root.winfo_screenheight() - 86)
        root.geometry(f"{initial_width}x{initial_height}")
        root.minsize(690, 480)
        root.configure(bg=CANVAS)
        install_theme(root)

        # Scroll the whole layout on short displays, including all sidebar controls.
        viewport = tk.Canvas(root, bg=CANVAS, width=initial_width, height=initial_height,
                             highlightthickness=0, takefocus=0)
        scrollbar = ttk.Scrollbar(root, orient="vertical", command=viewport.yview)
        viewport.configure(yscrollcommand=scrollbar.set)
        root.grid_rowconfigure(0, weight=1)
        root.grid_columnconfigure(0, weight=1)
        viewport.grid(row=0, column=0, sticky="nsew")
        page = tk.Frame(viewport, bg=CANVAS)
        page_window = viewport.create_window(0, 0, anchor="nw", window=page, width=initial_width)
        page.columnconfigure(1, weight=1)
        page.rowconfigure(0, weight=1)

        rail = tk.Frame(page, bg=PAPER)
        rail.grid(row=0, column=0, sticky="ns")
        rail_body = tk.Frame(rail, bg=PAPER)
        rail_body.pack(fill="x", padx=22, pady=25)
        self._build_sidebar(rail_body)

        main = tk.Frame(page, bg=CANVAS)
        main.grid(row=0, column=1, sticky="nsew", padx=24, pady=(22, 15))
        head = tk.Frame(main, bg=CANVAS)
        head.pack(fill="x", pady=(0, 15))
        label(head, "通道调节", size=23, bold=True).pack(side="left")
        label(head, "50 Hz   /   1000–2000 µs", size=10, color=MUTED).pack(side="right", anchor="s", pady=5)

        rack = tk.Frame(main, bg=CANVAS)
        rack.pack(fill="x")
        rack.columnconfigure(0, weight=1, uniform="cards")
        self.cards = [self._build_card(rack, i) for i in range(4)]
        self.card_columns = 0

        foot = tk.Frame(main, bg=CANVAS)
        foot.pack(fill="x", pady=(6, 0))
        footer_line = tk.Frame(foot, bg=CANVAS)
        footer_line.pack(fill="x")
        self.log_expanded = False
        self.log_toggle = ttk.Button(footer_line, text="▸  通信记录", style="Quiet.TButton",
                                     command=self._toggle_log)
        self.log_toggle.pack(side="left")
        self.feedback = label(footer_line, variable=self.hint, size=9, color=MUTED, justify="right")
        self.feedback.pack(side="right", fill="x", expand=True, padx=(12, 1))
        self.feedback.configure(anchor="e")
        self.log_frame = tk.Frame(foot, bg=LINE, padx=1, pady=1)
        self.log_box = tk.Text(self.log_frame, height=5, bg=PAPER, fg=INK, relief="flat",
                               font=("Consolas", 10), state="disabled", padx=12, pady=7,
                               highlightthickness=0, wrap="word")
        log_scroll = ttk.Scrollbar(self.log_frame, orient="vertical", command=self.log_box.yview)
        self.log_box.configure(yscrollcommand=log_scroll.set)
        log_scroll.pack(side="right", fill="y")
        self.log_box.pack(side="left", fill="both", expand=True)
        self.log("离线模拟：不会打开串口。" if self.simulate else "等待连接 F103 调试固件。")
        last_view_size = last_content_size = None

        def fit_view(event):
            nonlocal last_view_size
            size = (event.width, event.height)
            if size == last_view_size or min(size) < 2:
                return
            last_view_size = size
            viewport.itemconfigure(page_window, width=event.width)
            page.rowconfigure(0, minsize=event.height)
            available = event.width - rail.winfo_reqwidth() - 48
            min_card = max(card.winfo_reqwidth() for card in self.cards)
            self._arrange_cards(2 if available >= 2 * min_card + 12 else 1)
            self.feedback.configure(wraplength=max(140, available - self.log_toggle.winfo_reqwidth() - 28))

        def fit_scroll(event):
            nonlocal last_content_size
            size = (event.width, event.height)
            if size != last_content_size:
                last_content_size = size
                viewport.configure(scrollregion=(0, 0, *size))
            if event.height > viewport.winfo_height() and viewport.winfo_height() > 1:
                if not scrollbar.winfo_manager():
                    scrollbar.place(relx=1, y=0, anchor="ne", relheight=1)
            elif scrollbar.winfo_manager():
                scrollbar.place_forget()
                viewport.yview_moveto(0)

        self._arrange_cards(2)

        def wheel(event):
            if event.widget is self.log_box or event.widget.winfo_class() in ("TSpinbox", "TCombobox"):
                return
            if scrollbar.winfo_ismapped() and event.delta:
                viewport.yview_scroll(-1 if event.delta > 0 else 1, "units")

        def reveal_focus(event):
            if not scrollbar.winfo_ismapped() or not str(event.widget).startswith(str(page) + "."):
                return
            top = event.widget.winfo_rooty() - viewport.winfo_rooty()
            bottom = top + event.widget.winfo_height()
            offset = min(0, top - 4) if top < 0 else max(0, bottom + 4 - viewport.winfo_height())
            if offset:
                viewport.yview_moveto((viewport.canvasy(0) + offset) / max(1, page.winfo_height()))

        viewport.bind("<Configure>", fit_view)
        page.bind("<Configure>", fit_scroll)
        root.bind("<MouseWheel>", wheel, add="+")
        root.bind("<FocusIn>", reveal_focus, add="+")

    def _build_sidebar(self, rail):
        brand = tk.Frame(rail, bg=PAPER)
        brand.pack(fill="x", pady=(0, 27))
        wordmark = tk.Frame(brand, bg=PAPER)
        wordmark.pack(anchor="w")
        label(wordmark, "DART", size=16, bold=True).pack(side="left")
        logo_name = "dart-logo-ui@2x.png" if self.root.winfo_fpixels("1i") >= 168 else "dart-logo-ui.png"
        logo_path = Path(__file__).resolve().parent / "assets" / logo_name
        self.brand_logo = tk.PhotoImage(master=self.root, file=str(logo_path))
        tk.Label(wordmark, image=self.brand_logo, bg=PAPER, borderwidth=0, padx=0, pady=0).pack(
            side="left", padx=(8, 0))
        label(brand, "PWM 调试台", size=9, color=MUTED).pack(anchor="w")

        label(rail, "串口连接", size=12, bold=True).pack(anchor="w")
        self.connection_label = label(rail, variable=self.connection_text, size=9, color=MUTED)
        self.connection_label.pack(anchor="w", pady=(3, 10))
        ports = tk.Frame(rail, bg=PAPER)
        ports.pack(fill="x")
        self.port_box = ttk.Combobox(ports, textvariable=self.port, width=10, style="Field.TCombobox")
        self.port_box.pack(side="left", fill="x", expand=True)
        self.refresh_button = ttk.Button(ports, text="刷新", style="Quiet.TButton", command=self.refresh_ports)
        self.refresh_button.pack(side="left", padx=(3, 0))

        actions = tk.Frame(rail, bg=PAPER)
        actions.pack(fill="x", pady=(8, 0))
        self.connect_button = ttk.Button(actions, text="连接模拟器" if self.simulate else "连接",
                                         style="Soft.TButton", command=self.connect)
        self.connect_button.pack(side="left", fill="x", expand=True)
        self.disconnect_button = ttk.Button(actions, text="断开", style="Quiet.TButton",
                                            command=self.disconnect, state="disabled")
        self.disconnect_button.pack(side="right", padx=(4, 0))
        label(rail, "115200 baud", size=9, color=MUTED).pack(anchor="w", pady=(7, 0))
        if self.simulate:
            self.port_box.configure(state="disabled")
            self.refresh_button.configure(state="disabled")

        tk.Frame(rail, bg=LINE, height=1).pack(fill="x", pady=19)
        label(rail, "输出状态", size=12, bold=True).pack(anchor="w")
        status = tk.Frame(rail, bg=CANVAS, padx=9, pady=6)
        status.pack(fill="x", pady=(8, 9))
        indicator = tk.Canvas(status, width=10, height=10, bg=CANVAS, highlightthickness=0, takefocus=0)
        indicator.pack(side="left", padx=(0, 6))
        dot = indicator.create_oval(1, 1, 8, 8, fill=MUTED, outline="")
        status_text = label(status, variable=self.output_text, size=9)
        status_text.pack(side="left")

        def paint_status(*_):
            on = self.output_on and self.ready
            bg, fg = (MINT, ACCENT) if on else (CANVAS, MUTED)
            status.configure(bg=bg)
            status_text.configure(bg=bg, fg=fg)
            indicator.configure(bg=bg)
            indicator.itemconfigure(dot, fill=fg)

        self.output_text.trace_add("write", paint_status)
        self.connection_text.trace_add("write", lambda *_: self.connection_label.configure(
            fg=ACCENT if self.ready else MUTED))
        paint_status()
        self.enable_button = ttk.Button(rail, text="开启输出", style="Primary.TButton",
                                        command=self.enable, state="disabled")
        self.enable_button.pack(fill="x")
        self.stop_button = ttk.Button(rail, text="关闭输出", style="Stop.TButton",
                                      command=self.disable, state="disabled")
        self.stop_button.pack(fill="x", pady=(6, 0))

        tk.Frame(rail, bg=LINE, height=1).pack(fill="x", pady=19)
        step_line = tk.Frame(rail, bg=PAPER)
        step_line.pack(fill="x")
        label(step_line, "微调步长", size=10).pack(side="left")
        label(step_line, "µs", size=9, color=MUTED).pack(side="right", padx=(5, 0))
        self.step_box = ttk.Spinbox(step_line, from_=1, to=100, increment=1, width=3,
                                    textvariable=self.step, style="Field.TSpinbox")
        self.step_box.pack(side="right")
        ttk.Button(rail, text="全部回中", style="Soft.TButton", command=self.all_neutral).pack(fill="x", pady=(9, 0))

        tk.Frame(rail, bg=LINE, height=1).pack(fill="x", pady=19)
        label(rail, "标定文件", size=12, bold=True).pack(anchor="w")
        files = tk.Frame(rail, bg=PAPER)
        files.pack(fill="x", pady=(9, 0))
        for column, (text, command) in enumerate((("载入标定", self.load_profile), ("保存标定", self.save_profile))):
            files.columnconfigure(column, weight=1, uniform="files")
            ttk.Button(files, text=text, style="Soft.TButton", command=command).grid(
                row=0, column=column, sticky="ew", padx=(5 if column else 0, 0))

    def _build_card(self, parent, i):
        card = ChannelCard(parent)
        body = card.body
        head = tk.Frame(body, bg=PAPER)
        head.pack(fill="x")
        label(head, f"CH{i + 1}", size=16, bold=True).pack(side="left")
        label(head, SERVO_PINS[i], size=9, color=MUTED).pack(side="left", padx=(7, 0), pady=(3, 0))
        ttk.Entry(head, textvariable=self.labels[i], width=9, style="Field.TEntry").pack(side="right")
        label(head, "位置", size=9, color=MUTED).pack(side="right", padx=6)

        value_row = tk.Frame(body, bg=PAPER)
        value_row.pack(fill="x", pady=(12, 4))
        label(value_row, "目标", size=9, color=MUTED).pack(side="left", padx=(0, 5))
        entry = ttk.Entry(value_row, textvariable=self.values[i], width=5, justify="center",
                          style="Number.TEntry", font=("Segoe UI", 22, "bold"))
        entry.pack(side="left")
        entry.bind("<Return>", lambda event: self.commit_value(i))
        entry.bind("<FocusOut>", lambda event: self.commit_value(i))
        label(value_row, "µs", size=10, color=MUTED).pack(side="left", padx=4)
        for sign, direction in (("+", 1), ("−", -1)):
            ttk.Button(value_row, text=sign, width=2, style="Mini.TButton",
                       command=lambda d=direction: self.nudge(i, d)).pack(side="right", padx=(5, 0))

        scale = ttk.Scale(body, from_=MIN_US, to=MAX_US, variable=self.scales[i],
                          style="Mint.Horizontal.TScale", takefocus=True,
                          command=lambda value: self.slide(i, value))
        scale.pack(fill="x", pady=(0, 4))
        scale.bind("<Left>", lambda event: self.nudge(i, -1) or "break")
        scale.bind("<Right>", lambda event: self.nudge(i, 1) or "break")

        # A small reference mark makes the saved neutral visible along the track.
        marks = tk.Canvas(body, height=7, bg=PAPER, highlightthickness=0, takefocus=0)
        marks.pack(fill="x")

        def draw_neutral(*_):
            x, _y = scale.coords(self.neutrals[i].get())
            marks.delete("neutral")
            marks.create_polygon(x-3, 6, x, 2, x+3, 6, fill=MUTED, outline="", tags="neutral")

        scale.bind("<Configure>", lambda event: draw_neutral())
        self.neutrals[i].trace_add("write", draw_neutral)

        readings = tk.Frame(body, bg=PAPER)
        readings.pack(fill="x", pady=(2, 7))
        label(readings, "已确认", size=9, color=MUTED).pack(side="left")
        label(readings, variable=self.applied[i], size=10, color=ACCENT, bold=True).pack(side="left", padx=(6, 2))
        label(readings, "µs", size=9, color=MUTED).pack(side="left")
        label(readings, variable=self.neutral_text[i], size=10).pack(side="right")
        label(readings, "中立点", size=9, color=MUTED).pack(side="right", padx=6)
        tk.Frame(body, bg=LINE, height=1).pack(fill="x")
        actions = tk.Frame(body, bg=PAPER)
        actions.pack(anchor="e", pady=(6, 0))
        ttk.Button(actions, text="记为中立", style="Quiet.TButton",
                   command=lambda: self.remember_neutral(i)).pack(side="left", padx=(0, 4))
        ttk.Button(actions, text="回中", style="Soft.TButton",
                   command=lambda: self.set_target(i, self.neutrals[i].get())).pack(side="left")
        return card

    def _arrange_cards(self, columns):
        if self.card_columns == columns:
            return
        self.card_columns = columns
        rack = self.cards[0].master
        rack.columnconfigure(1, weight=int(columns == 2), uniform="cards" if columns == 2 else "")
        for i, card in enumerate(self.cards):
            row, col = divmod(i, columns)
            card.grid(row=row, column=col, sticky="nsew", padx=(6 if col else 0, 6 if columns == 2 and not col else 0),
                      pady=(0, 12))

    def _toggle_log(self):
        self.log_expanded = not self.log_expanded
        self.log_toggle.configure(text=("▾" if self.log_expanded else "▸") + "  通信记录")
        if self.log_expanded:
            self.log_frame.pack(fill="x", pady=(6, 0))
            self.log_box.see("end")
        else:
            self.log_frame.pack_forget()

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
                if not self.log_expanded:
                    self._toggle_log()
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
            {"channel": i + 1, "pin": SERVO_PINS[i], "label": self.labels[i].get(), "neutral_us": self.neutrals[i].get()}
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
