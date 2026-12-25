"""Serial backend for the manual F103 PWM panel; never flashes a board."""

from collections import deque
from dataclasses import dataclass
import re
import secrets
import threading
import time

MIN_US = 1000
MAX_US = 2000
PWM_MAP = "4321"  # 舵机 1..4 对应 TIM2 通道；命令本身不换序。
SERVO_PINS = tuple(f"PA{int(ch) - 1}" for ch in PWM_MAP)
DEFAULT_PULSES = (1434, 1436, 1512, 1561)
SIMULATED_NEUTRALS = DEFAULT_PULSES  # CH1–CH4, µs


class ProtocolError(RuntimeError):
    """The board did not confirm a requested operation."""


def validate_pulses(values):
    values = tuple(values)
    if len(values) != 4 or any(type(v) is not int or not MIN_US <= v <= MAX_US for v in values):
        raise ValueError("四路 PWM 必须是 1000～2000 μs 的整数。")
    return values


@dataclass(frozen=True)
class BoardStatus:
    version: str
    active: bool
    pwm: bool
    pulses: tuple


class _Protocol:
    def __init__(self, connection, emit, timeout=1.0, char_delay=0.005):
        self.connection = connection
        self.emit = emit
        self.timeout = timeout
        self.char_delay = char_delay
        self.trusted = False
        self.buffer = bytearray()
        self.lines = deque()

    def _receive(self, blocking=False):
        available = self.connection.in_waiting
        if not available and not blocking:
            return
        data = self.connection.read(min(available, 4096) if available else 1)
        self.buffer.extend(data)
        if len(self.buffer) > 16384:
            raise ProtocolError("串口数据过长，未收到完整文本行。")
        while b"\n" in self.buffer:
            line, _, remaining = self.buffer.partition(b"\n")
            self.buffer = bytearray(remaining)
            self.lines.append(line.decode("ascii", "replace").strip())

    def _check_line(self, line):
        if line.startswith("BOOT ") and self.trusted:
            self.trusted = False
            raise ProtocolError("控制板已重启，请重新连接后手动开启输出。")
        if line == "EVENT PWM TIMEOUT":
            raise ProtocolError("控制板报告 PWM 续期超时，已停止本次连接。")
        if line.startswith("ERR ") and not re.fullmatch(
                r"ERR txdrop=\d+ spierr=\d+ uarterr=\d+ crc=\d+", line):
            if line == "ERR DEBUG MODE REQUIRED":
                self.trusted = False
            raise ProtocolError("控制板拒绝命令：" + line)

    def poll(self):
        self._receive()
        while self.lines:
            line = self.lines.popleft()
            self._check_line(line)
            if line:
                self.emit("log", "← " + line)

    def _send(self, command):
        # Process pending events before a new command; there is only one writer.
        self.poll()
        if command != "PWM KEEP":
            self.emit("log", "→ " + command)
        for byte in (command + "\n").encode("ascii"):
            if self.connection.write(bytes((byte,))) != 1:
                raise ProtocolError("串口写入不完整。")
            if self.char_delay:
                time.sleep(self.char_delay)

    def _responses(self):
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            self._receive(blocking=True)
            while self.lines:
                line = self.lines.popleft()
                self._check_line(line)
                if line:
                    yield line
        raise ProtocolError("等待控制板确认超时，请检查串口连接。")

    def command(self, command, expected):
        self._send(command)
        for line in self._responses():
            if command != "PWM KEEP":
                self.emit("log", "← " + line)
            if line == expected:
                return

    def status(self):
        self._send("STATUS")
        header = None
        pulses = None
        for line in self._responses():
            self.emit("log", "← " + line)
            if line.startswith("DART F103 "):
                fields = dict(re.findall(r"(\w+)=([^ ]+)", line))
                if (fields.get("v") != "2.1.0-debug" or fields.get("mode") != "DEBUG"
                        or fields.get("mode_id") != "1"):
                    self.trusted = False
                    raise ProtocolError("需要 2.1.0-debug 调试固件；当前模式不允许手动 PWM 调节。")
                if fields.get("pwm_map") != PWM_MAP:
                    self.trusted = False
                    raise ProtocolError(f"舵机接线映射不匹配，需要 pwm_map={PWM_MAP} 的调试固件。")
                if fields.get("active") not in ("0", "1") or fields.get("pwm") not in ("0", "1"):
                    raise ProtocolError("STATUS 启用状态字段不完整。")
                header = fields
            match = re.fullmatch(r"PWM us=(\d+),(\d+),(\d+),(\d+) timeout_ms=(\d+)", line)
            if header is not None and match:
                pulses = validate_pulses(int(match[i]) for i in range(1, 5))
                if match[5] != "3000":
                    raise ProtocolError("调试固件的 PWM 超时参数不匹配。")
            if line == "DEBUG manual_pwm=1" and header is not None and pulses is not None:
                self.trusted = True
                return BoardStatus(header["v"], header["active"] == "1", header["pwm"] == "1", pulses)


class _SimulatedSerial:
    """Small protocol simulator. It never imports pyserial or opens a device."""
    def __init__(self):
        self.pulses = list(SIMULATED_NEUTRALS)
        self.pwm = False
        self.active = False
        self.pending = bytearray()
        self.received = bytearray()
        self.last_manual = time.monotonic()

    @property
    def in_waiting(self):
        if self.pwm and time.monotonic() - self.last_manual >= 3:
            self.pwm = False
            self.pending.extend(b"EVENT PWM TIMEOUT\r\n")
        return len(self.pending)

    def read(self, size=1):
        data = bytes(self.pending[:size])
        del self.pending[:size]
        if not data:
            time.sleep(0.01)
        return data

    def write(self, data):
        self.received.extend(data)
        while b"\n" in self.received:
            raw, _, rest = self.received.partition(b"\n")
            self.received = bytearray(rest)
            command = raw.decode("ascii").strip()
            reply = ""
            if command.startswith("PING "):
                reply = "PONG " + command[5:]
            elif command == "STATUS":
                reply = ("DART F103 v=2.1.0-debug mode=DEBUG mode_id=1 active={} pwm={} watch=0 pwm_map={}\r\n"
                         "IMU clk=72000000 aid=1E gid=0F acc=1 gyro=1 samples=0 late=0\r\n"
                         "ERR txdrop=0 spierr=0 uarterr=0 crc=0\r\n"
                         "PWM us={},{},{},{} timeout_ms=3000\r\n"
                         "DEBUG manual_pwm=1").format(
                             int(self.active), int(self.pwm), PWM_MAP, *self.pulses)
            elif command == "H7 AUTO OFF":
                reply = "OK H7 TX"
            elif command == "IMU STOP":
                self.active = False
                reply = "IMU STOPPED"
            elif command in ("PWM ON", "PWM OFF", "PWM KEEP"):
                self.last_manual = time.monotonic()
                if command != "PWM KEEP":
                    self.pwm = command == "PWM ON"
                reply = {"PWM ON": "OK PWM ON timeout=3000ms", "PWM OFF": "OK PWM OFF",
                         "PWM KEEP": "OK KEEP"}[command]
            elif re.fullmatch(r"PWM [1-4] \d+", command):
                _, channel, pulse = command.split()
                if MIN_US <= int(pulse) <= MAX_US:
                    self.pulses[int(channel) - 1] = int(pulse)
                    self.last_manual = time.monotonic()
                    reply = "OK PWM SET"
            if reply:
                self.pending.extend((reply + "\r\n").encode("ascii"))
        return len(data)

    def reset_input_buffer(self):
        self.pending.clear()

    def close(self):
        pass


class DebugWorker(threading.Thread):
    """One serial owner; UI methods only change a bounded latest-value mailbox.

    Events are ``(kind, payload)`` pairs. Call heartbeat() from the UI event loop
    at least every 1.5 seconds, including while connecting. Nothing auto-enables.
    ``serial_factory`` is an optional pyserial-compatible factory for tests.
    """
    def __init__(self, port, events, simulate=False, *, serial_factory=None):
        super().__init__(name="F103-PWM", daemon=True)
        self.port = port
        self.events = events
        self.simulate = simulate
        self.serial_factory = serial_factory
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._closing = threading.Event()
        self._ready = False
        self._targets = DEFAULT_PULSES
        self._requested = False
        self._off_requested = False
        self._heartbeat = time.monotonic()
        self._output = False
        self._confirmed = list(DEFAULT_PULSES)

    def _emit(self, kind, payload):
        self.events.put((kind, payload))

    def heartbeat(self):
        with self._lock:
            self._heartbeat = time.monotonic()

    def set_targets(self, values):
        values = validate_pulses(values)
        with self._lock:
            if not self._ready or self._closing.is_set():
                raise RuntimeError("串口尚未就绪。")
            self._targets = values
        self._wake.set()

    def enable(self):
        with self._lock:
            if not self._ready or self._closing.is_set():
                raise RuntimeError("串口尚未就绪。")
            self._requested = True
        self._wake.set()

    def disable(self):
        with self._lock:
            self._requested = False
            self._off_requested = True
        self._wake.set()

    def shutdown(self):
        self.disable()
        self._closing.set()
        self._wake.set()

    def _snapshot(self):
        with self._lock:
            if time.monotonic() - self._heartbeat > 1.5:
                raise ProtocolError("界面心跳中断，已停止续期并退出连接。")
            return self._requested, self._targets

    def _set(self, protocol, channel, pulse):
        protocol.command("PWM {} {}".format(channel + 1, pulse), "OK PWM SET")
        self._confirmed[channel] = pulse
        self._emit("applied", {"channel": channel + 1, "pulse": pulse})

    def _off(self, protocol):
        protocol.command("PWM OFF", "OK PWM OFF")
        self._output = False
        self._emit("output", False)

    def _initialize(self, protocol):
        token = "UI" + secrets.token_hex(4).upper()
        protocol.command("PING " + token, "PONG " + token)
        try:
            protocol.status()  # Refuse NORMAL/legacy/unknown before control or cleanup.
        except ProtocolError as exc:
            raise ProtocolError(str(exc) + " 请使用本次 build/pwm-debug 调试固件（STATUS 需含 DEBUG manual_pwm=1），或先用 --simulate 离线体验。") from exc
        if self._closing.is_set():
            return
        self._off(protocol)
        protocol.command("H7 AUTO OFF", "OK H7 TX")
        self._emit("log", "已请求 H750 关闭自动记录；转发确认不等于 H750 执行确认。")
        if self._closing.wait(0.8):
            return
        protocol.command("IMU STOP", "IMU STOPPED")
        status = protocol.status()
        if status.active or status.pwm:
            raise ProtocolError("IMU 或 PWM 未停止，无法开始手动调节。")
        with self._lock:
            self._targets = status.pulses
            self._confirmed = list(status.pulses)
            self._ready = True
        self._emit("ready", {"pulses": list(status.pulses), "version": status.version})

    def _loop(self, protocol):
        last_keep = last_status = time.monotonic()
        channel_cursor = 0
        while not self._closing.is_set():
            requested, targets = self._snapshot()
            protocol.poll()
            with self._lock:
                off_requested = self._off_requested
                self._off_requested = False
            if off_requested or (self._output and not requested):
                self._off(protocol)
                continue
            if requested and not self._output:
                # Preload every channel while output is off, then enable together.
                for channel in range(4):
                    requested, targets = self._snapshot()
                    if not requested or self._closing.is_set():
                        break
                    self._set(protocol, channel, targets[channel])
                requested, _ = self._snapshot()
                if requested and not self._closing.is_set():
                    protocol.command("PWM ON", "OK PWM ON timeout=3000ms")
                    self._output = True
                    last_keep = time.monotonic()
                    self._emit("output", True)
                continue
            now = time.monotonic()
            if self._output and now - last_keep >= 0.5:
                protocol.command("PWM KEEP", "OK KEEP")
                last_keep = time.monotonic()
                continue
            if now - last_status >= 1.0:
                status = protocol.status()
                if status.pwm != self._output or list(status.pulses) != self._confirmed:
                    raise ProtocolError("板端 PWM 状态与已确认值不一致，请重新连接。")
                last_status = time.monotonic()
                continue
            # Round-robin fairness and only the most recent target per channel.
            for offset in range(4):
                channel = (channel_cursor + offset) % 4
                if targets[channel] != self._confirmed[channel]:
                    self._set(protocol, channel, targets[channel])
                    channel_cursor = (channel + 1) % 4
                    break
            else:
                self._wake.wait(0.02)
                self._wake.clear()

    def run(self):
        connection = None
        protocol = None
        try:
            if self.simulate:
                connection = _SimulatedSerial()
                self._emit("log", "模拟模式：所有应答均为本机生成，未打开串口。")
            else:
                factory = self.serial_factory
                if factory is None:
                    import serial
                    factory = serial.Serial
                connection = factory(self.port, 115200, timeout=0.05, write_timeout=0.5)
                connection.write(b"\n")
                self._closing.wait(0.2)
                connection.reset_input_buffer()
            protocol = _Protocol(connection, self._emit)
            if not self._closing.is_set():
                self._initialize(protocol)
                self._loop(protocol)
        except Exception as exc:
            self._emit("error", str(exc))
        finally:
            with self._lock:
                self._ready = False
                self._requested = False
            if protocol is not None and protocol.trusted:
                try:
                    self._off(protocol)
                except Exception as exc:
                    self._emit("error", "未确认 PWM 关闭；停止续期后板端应在 3 秒内关闭。" + str(exc))
            if connection is not None:
                try:
                    connection.close()
                except Exception as exc:
                    self._emit("log", "关闭串口失败：" + str(exc))
            self._emit("closed", None)
