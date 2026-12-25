"""PWM panel regression checks using a byte-stream board; no ports or GUI opened."""

from copy import deepcopy
from pathlib import Path
import queue
import sys
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import pwm_debug as pwm

try:
    from pwm_debug_ui import validate_profile
except ModuleNotFoundError as exc:
    if exc.name != "tkinter":
        raise
    validate_profile = None


class FakeBoard:
    """Independent ASCII peer, including split replies and unsolicited events."""

    def __init__(self, mode="DEBUG", manual=True, fragment=7):
        self.mode = mode
        self.manual = manual
        self.fragment = fragment
        self.pulses = [1500, 1500, 1575, 1500]
        self.active = False
        self.pwm = False
        self.pending = bytearray()
        self.input = bytearray()
        self.commands = []
        self.closed = False
        self.on_command = None
        self.status_transform = lambda value: value
        self.overrides = {}

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, size):
        size = min(size, self.fragment)
        result = bytes(self.pending[:size])
        del self.pending[:size]
        return result

    def write(self, data):
        self.input.extend(data)
        while b"\n" in self.input:
            raw, _, rest = self.input.partition(b"\n")
            self.input = bytearray(rest)
            command = raw.decode("ascii").strip()
            if not command:
                continue
            self.commands.append(command)
            if command in self.overrides:
                response = self.overrides[command]
            elif command.startswith("PING "):
                response = "PONG " + command[5:]
            elif command == "STATUS":
                debug = self.mode == "DEBUG"
                response = (
                    f"DART F103 v=2.1.0-{'debug' if debug else 'normal'} "
                    f"mode={self.mode} mode_id={int(debug)} "
                    f"active={int(self.active)} pwm={int(self.pwm)} watch=0 pwm_map=4321\r\n"
                    "IMU clk=72000000 aid=1E gid=0F acc=1 gyro=1 samples=42 late=0\r\n"
                    "ERR txdrop=2 spierr=0 uarterr=1 crc=0\r\n"
                    f"PWM us={','.join(map(str, self.pulses))} timeout_ms={3000 if debug else 0}"
                )
                if self.manual:
                    response += "\r\nDEBUG manual_pwm=1"
                response = self.status_transform(response)
            elif command == "H7 AUTO OFF":
                response = "OK H7 TX\r\nH7: AUTO OFF"
            elif command == "IMU STOP":
                self.active = False
                response = "IMU STOPPED"
            elif command == "PWM ON":
                self.pwm = True
                response = "OK PWM ON timeout=3000ms"
            elif command == "PWM OFF":
                self.pwm = False
                response = "OK PWM OFF"
            elif command == "PWM KEEP":
                response = "OK KEEP"
            elif command.startswith("PWM "):
                _, channel, pulse = command.split()
                self.pulses[int(channel) - 1] = int(pulse)
                response = "OK PWM SET"
            else:
                raise AssertionError("Unexpected command: " + command)
            if response:
                self.pending.extend((response + "\r\n").encode("ascii"))
            if self.on_command:
                self.on_command(command)
        return len(data)

    def reset_input_buffer(self):
        self.pending.clear()

    def close(self):
        self.closed = True


class FastProtocol(pwm._Protocol):
    def __init__(self, connection, emit):
        super().__init__(connection, emit, timeout=0.02, char_delay=0)


class PwmProtocolTests(unittest.TestCase):
    def protocol(self, board):
        self.events = []
        return FastProtocol(board, lambda *event: self.events.append(event))

    def test_status_handles_fragmented_replies_and_error_counters(self):
        self.assertEqual(pwm.SERVO_PINS, ("PA3", "PA2", "PA1", "PA0"))
        board = FakeBoard(fragment=1)
        board.active = True
        board.pulses = [1000, 2000, 1575, 1499]
        protocol = self.protocol(board)
        status = protocol.status()
        self.assertEqual(status.pulses, (1000, 2000, 1575, 1499))
        self.assertTrue(status.active)
        self.assertFalse(status.pwm)
        self.assertTrue(protocol.trusted)
        self.assertIn(("log", "← DEBUG manual_pwm=1"), self.events)

    def test_missing_or_invalid_status_does_not_become_trusted(self):
        transforms = [
            lambda s: s.replace("active=0", "active=2"),
            lambda s: s.replace("pwm=0 ", ""),
            lambda s: s.replace("mode_id=1", "mode_id=0"),
            lambda s: s.replace("pwm_map=4321", "pwm_map=1234"),
            lambda s: s.replace("timeout_ms=3000", "timeout_ms=0"),
            lambda s: s.replace("1500,1500,1575,1500", "999,1500,1575,1500"),
            lambda s: s.replace("DEBUG manual_pwm=1", "DEBUG manual_pwm=0"),
        ]
        for transform in transforms:
            with self.subTest(transform=transform):
                board = FakeBoard()
                board.status_transform = transform
                protocol = self.protocol(board)
                with self.assertRaises((pwm.ProtocolError, ValueError)):
                    protocol.status()
                self.assertFalse(protocol.trusted)
                self.assertEqual(board.commands, ["STATUS"])

    def test_boot_and_pwm_timeout_are_not_acknowledgements(self):
        for line in ("BOOT Dart F103 2.1.0-debug", "EVENT PWM TIMEOUT"):
            with self.subTest(line=line):
                board = FakeBoard(fragment=4096)
                protocol = self.protocol(board)
                protocol.trusted = True
                board.pending.extend((line + "\r\n").encode())
                with self.assertRaises(pwm.ProtocolError):
                    protocol.command("PWM ON", "OK PWM ON timeout=3000ms")
                self.assertEqual(board.commands, [])
                if line.startswith("BOOT"):
                    self.assertFalse(protocol.trusted)

    def test_simulator_reports_manual_isolation_capability(self):
        protocol = self.protocol(pwm._SimulatedSerial())
        self.assertEqual(protocol.status().pulses, (1434, 1436, 1512, 1561))
        self.assertIn(("log", "← DEBUG manual_pwm=1"), self.events)

    def test_invalid_targets_never_reach_a_worker_mailbox(self):
        worker = pwm.DebugWorker("unused", queue.Queue())
        for values in ([1500] * 3, [1500] * 5, [999, 1500, 1500, 1500],
                       [2001, 1500, 1500, 1500], [True, 1500, 1500, 1500],
                       [1500.0, 1500, 1500, 1500]):
            with self.subTest(values=values), self.assertRaises(ValueError):
                worker.set_targets(values)
        with self.assertRaises(RuntimeError):
            worker.set_targets([1500] * 4)
        with self.assertRaises(RuntimeError):
            worker.enable()


class PwmWorkerTests(unittest.TestCase):
    def make_worker(self, board):
        events = queue.Queue()
        worker = pwm.DebugWorker("FAKE", events, serial_factory=lambda *a, **k: board)
        return worker, events

    @staticmethod
    def drain(events):
        result = []
        while not events.empty():
            result.append(events.get_nowait())
        return result

    def run_worker(self, worker):
        # Keep the production run/cleanup path, omitting only startup delays.
        with mock.patch.object(pwm, "_Protocol", FastProtocol), \
                mock.patch.object(worker._closing, "wait", return_value=False):
            worker.run()

    def test_normal_old_debug_and_missing_header_never_send_control_or_cleanup(self):
        boards = [FakeBoard(mode="NORMAL"), FakeBoard(manual=False), FakeBoard(), FakeBoard()]
        boards[2].status_transform = lambda s: s.replace("DART F103", "UNRECOGNIZED")
        boards[3].status_transform = lambda s: s.replace(" pwm_map=4321", "")
        for board in boards:
            with self.subTest(mode=board.mode, manual=board.manual):
                worker, events = self.make_worker(board)
                worker._loop = mock.Mock(side_effect=AssertionError("must reject before ready"))
                self.run_worker(worker)
                self.assertEqual(len(board.commands), 2, board.commands)
                self.assertTrue(board.commands[0].startswith("PING "))
                self.assertEqual(board.commands[1], "STATUS")
                self.assertTrue(board.closed)
                messages = self.drain(events)
                self.assertTrue(any(kind == "error" for kind, _ in messages))
                self.assertFalse(any(kind == "ready" for kind, _ in messages))
                self.assertEqual(messages[-1], ("closed", None))

    def test_preloads_four_channels_before_on_and_closes_on_shutdown(self):
        board = FakeBoard()
        worker, events = self.make_worker(board)
        run_loop = worker._loop

        def loop(protocol):
            worker.set_targets([1100, 1300, 1700, 1900])
            worker.enable()
            board.on_command = lambda command: worker.shutdown() if command == "PWM ON" else None
            run_loop(protocol)

        worker._loop = loop
        self.run_worker(worker)
        on = board.commands.index("PWM ON")
        self.assertEqual(board.commands[on - 4:on], ["PWM 1 1100", "PWM 2 1300", "PWM 3 1700", "PWM 4 1900"])
        self.assertEqual(board.commands[-1], "PWM OFF")
        self.assertFalse(board.pwm)
        self.assertTrue(board.closed)
        messages = self.drain(events)
        self.assertIn(("output", True), messages)
        self.assertFalse(any(kind == "error" for kind, _ in messages), messages)

    def test_shutdown_during_preload_does_not_enable_output(self):
        board = FakeBoard()
        worker, events = self.make_worker(board)
        run_loop = worker._loop

        def loop(protocol):
            worker.enable()
            board.on_command = lambda command: worker.shutdown() if command.startswith("PWM 1 ") else None
            run_loop(protocol)

        worker._loop = loop
        self.run_worker(worker)
        self.assertNotIn("PWM ON", board.commands)
        self.assertEqual(board.commands[-1], "PWM OFF")
        self.assertFalse(any(kind == "error" for kind, _ in self.drain(events)))

    def test_slider_updates_only_send_the_latest_value(self):
        board = FakeBoard()
        worker, events = self.make_worker(board)
        run_loop = worker._loop

        def loop(protocol):
            for pulse in range(1501, 1601):
                worker.set_targets([pulse, 1500, 1575, 1500])
            board.on_command = lambda command: worker.shutdown() if command.startswith("PWM 1 ") else None
            run_loop(protocol)

        worker._loop = loop
        self.run_worker(worker)
        commands = [command for command in board.commands if command.startswith("PWM 1 ")]
        self.assertEqual(commands, ["PWM 1 1600"])
        self.assertNotIn("PWM ON", board.commands)
        self.assertIn(("applied", {"channel": 1, "pulse": 1600}), self.drain(events))

    def test_missing_set_ack_does_not_enable_or_mark_value_applied(self):
        board = FakeBoard()
        board.overrides["PWM 1 1500"] = "ERR TEST FAILURE"
        worker, events = self.make_worker(board)
        run_loop = worker._loop

        def loop(protocol):
            worker.enable()
            run_loop(protocol)

        worker._loop = loop
        self.run_worker(worker)
        self.assertNotIn("PWM ON", board.commands)
        self.assertEqual(board.commands[-1], "PWM OFF")
        self.assertFalse(any(kind == "applied" for kind, _ in self.drain(events)))

    def test_ui_heartbeat_expiry_stops_and_closes_without_enabling(self):
        board = FakeBoard()
        worker, events = self.make_worker(board)
        run_loop = worker._loop

        def loop(protocol):
            worker.enable()
            worker._heartbeat = -1000
            run_loop(protocol)

        worker._loop = loop
        self.run_worker(worker)
        self.assertNotIn("PWM ON", board.commands)
        self.assertEqual(board.commands[-1], "PWM OFF")
        self.assertTrue(any(kind == "error" and "心跳" in value for kind, value in self.drain(events)))

    def test_timeout_or_reboot_never_automatically_reenables(self):
        for event in ("EVENT PWM TIMEOUT", "BOOT Dart F103 2.1.0-debug"):
            with self.subTest(event=event):
                board = FakeBoard(fragment=4096)
                worker, events = self.make_worker(board)
                run_loop = worker._loop

                def loop(protocol):
                    worker.enable()
                    board.pending.extend((event + "\r\n").encode())
                    run_loop(protocol)

                worker._loop = loop
                self.run_worker(worker)
                self.assertNotIn("PWM ON", board.commands)
                self.assertTrue(board.closed)
                self.assertTrue(any(kind == "error" for kind, _ in self.drain(events)))

    def test_runtime_imu_sampling_does_not_reject_isolated_firmware(self):
        board = FakeBoard()
        worker, events = self.make_worker(board)
        run_loop = worker._loop

        def loop(protocol):
            board.active = True
            clock = [0.0]
            snapshot = worker._snapshot

            def advance_snapshot():
                clock[0] += 0.4
                worker.heartbeat()
                return snapshot()

            board.on_command = lambda command: worker.shutdown() if command == "STATUS" else None
            with mock.patch.object(pwm.time, "monotonic", side_effect=lambda: clock[0]), \
                    mock.patch.object(worker, "_snapshot", side_effect=advance_snapshot), \
                    mock.patch.object(worker._wake, "wait", return_value=False):
                run_loop(protocol)

        worker._loop = loop
        self.run_worker(worker)
        self.assertEqual(board.commands.count("STATUS"), 3)
        self.assertFalse(any(kind == "error" for kind, _ in self.drain(events)))


@unittest.skipIf(validate_profile is None, "Tkinter unavailable; profile validator import skipped")
class PwmProfileTests(unittest.TestCase):
    def profile(self):
        return {"format": "dart-pwm-neutral-v1", "channels": [
            {"channel": i + 1, "pin": f"PA{i}", "label": f"位置 {i + 1}", "neutral_us": value}
            for i, value in enumerate((1000, 1500, 1575, 2000))
        ]}

    def test_valid_profile_keeps_channel_order_and_does_not_mutate_input(self):
        data = self.profile()
        before = deepcopy(data)
        self.assertEqual(validate_profile(data), [("位置 1", 1000), ("位置 2", 1500), ("位置 3", 1575), ("位置 4", 2000)])
        self.assertEqual(data, before)

    def test_malformed_or_out_of_range_profiles_are_rejected(self):
        cases = [None, {}, {"format": "unknown"}, {"format": "dart-pwm-neutral-v1", "channels": []}]
        for key, value in (("neutral_us", 999), ("neutral_us", 2001), ("neutral_us", True),
                           ("neutral_us", 1500.5), ("channel", 2), ("label", "line\nbreak"),
                           ("label", "x" * 65), ("label", None)):
            data = self.profile()
            data["channels"][0][key] = value
            cases.append(data)
        for data in cases:
            with self.subTest(data=data), self.assertRaises(ValueError):
                validate_profile(data)


if __name__ == "__main__":
    unittest.main()
