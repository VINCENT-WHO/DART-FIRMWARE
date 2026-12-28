"""Unit tests for the DART parameter tuner schema, header IO, and local HTTP API."""

from __future__ import annotations

from pathlib import Path
import json
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import param_schema as ps  # noqa: E402
import param_tuner_macos as pt_macos  # noqa: E402
import param_tuner_win as pt_win  # noqa: E402


class ParamSchemaTests(unittest.TestCase):
    def test_reads_all_real_repo_parameters(self):
        vals = ps.read_current_values(ROOT)
        self.assertEqual(len(vals), len(ps.PARAMETERS))
        self.assertEqual(vals["DART_CAMERA_EXPOSURE_US"], 1600)
        self.assertEqual(ps.PARAM_BY_ID["DART_CAMERA_EXPOSURE_US"]["default"], 1600)
        self.assertAlmostEqual(vals["DART_CAMERA_GAIN_RAW"], 2.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_LOS_Q_ACC"], 10.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_LOS_R"], 1.0, places=3)
        self.assertEqual(vals["GUIDE_YAW_MODE"], 2)
        self.assertAlmostEqual(vals["GUIDE_PN_RATE_N"], 12.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_PN_RATE_MAX_DPS"], 280.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_PITCH_START_US"], 1.30, places=3)
        self.assertAlmostEqual(vals["GUIDE_PN_PITCH_RATE_N"], 10.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_PN_PITCH_RATE_MAX_DPS"], 240.0, places=3)
        self.assertEqual(vals["F103_GUIDE_MAX_US"], 375)
        self.assertEqual(vals["F103_GUIDE_ROLL_RESERVE_US"], 0)
        self.assertEqual(vals["F103_ROLL_LIMIT_US"], 375)
        self.assertEqual(vals["F103_GUIDE_PITCH_ENABLE"], 1)
        self.assertAlmostEqual(vals["F103_GUIDE_PITCH_START_US"], 1.30, places=3)
        self.assertAlmostEqual(vals["F103_GUIDE_KW_PITCH_Q4"], 28.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_PN_N"], 3.5, places=3)
        self.assertAlmostEqual(vals["GUIDE_PN_V0_MPS"], 18.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_PN_AY_MAX_MPS2"], 3.5, places=3)
        self.assertAlmostEqual(vals["GUIDE_PN_KF_Q_ACC"], 1000.0, places=2)
        self.assertAlmostEqual(vals["GUIDE_PN_KF_R_DEG2"], 0.04, places=4)
        self.assertAlmostEqual(vals["F103_PN_KA_FF_Q4"], 14.0, places=3)
        self.assertAlmostEqual(vals["F103_PN_FF_START_US"], 1.2, places=3)
        self.assertAlmostEqual(vals["F103_PN_KA_FB_Q4"], 22.0, places=3)
        self.assertAlmostEqual(vals["F103_PN_KD_R_Q8"], 236 / 256, places=6)
        self.assertEqual(vals["F103_ROLL_ANGLE_KP_Q8"], 4.0)
        self.assertEqual(vals["F103_ROLL_KP_Q4"], 0.5)
        self.assertAlmostEqual(vals["F103_ROLL_KD_Q8"], 3/256, places=6)
        self.assertEqual(vals["F103_YAW_DAMP_ENABLE"], 1)
        self.assertAlmostEqual(vals["F103_YAW_HOLD_ANGLE_KP_Q8"], 12.0, places=4)
        self.assertAlmostEqual(vals["F103_YAW_DAMP_KD_Q8"], 448/256, places=6)
        self.assertAlmostEqual(vals["F103_YAW_HOLD_ACC_KD_Q8"], 8/256, places=6)
        self.assertAlmostEqual(vals["F103_YAW_HOLD_KI_Q4"], 35.0, places=4)
        self.assertEqual(vals["F103_YAW_HOLD_INT_LIMIT_US"], 80)
        self.assertEqual(vals["F103_YAW_DAMP_LIMIT_US"], 150)
        self.assertNotIn("F103_ROLL_KI_Q8", vals)
        self.assertNotIn("F103_ROLL_INT_DELAY_MS", vals)
        for servo, neutral in enumerate((1434, 1436, 1512, 1561), 1):
            key = f"F103_NEUTRAL_US_{servo}"
            self.assertEqual(vals[key], neutral)
            self.assertEqual(ps.PARAM_BY_ID[key]["default"], neutral)
        self.assertNotIn("F103_GUIDE_TEST", vals)
        self.assertNotIn("GUIDE_AFTER_DONE", vals)

    def test_roundtrip_write_preserves_comments_and_syncs_trigger(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            for rel in {p["file"] for p in ps.PARAMETERS}:
                dst = tmp / rel
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(ROOT / rel, dst)

            proposed = {
                "DART_CAMERA_EXPOSURE_US": 1800,
                "DART_CAMERA_GAIN_RAW": 6.5,
                "DART_AUTO_THRESHOLD_MG": 4.5,
                "GUIDE_LOS_Q_ACC": 15.5,
                "GUIDE_LOS_R": 2.5,
                "F103_ROLL_ANGLE_KP_Q8": 2.125,
                "F103_ROLL_KP_Q4": 0.375,
                "F103_ROLL_KD_Q8": 2/256,
                "F103_YAW_HOLD_ANGLE_KP_Q8": 10.0,
                "F103_YAW_DAMP_KD_Q8": 1.5,
                "F103_YAW_HOLD_ACC_KD_Q8": 6/256,
                "F103_YAW_HOLD_KI_Q4": 25.0,
                "F103_YAW_HOLD_INT_LIMIT_US": 70,
                "F103_YAW_DAMP_LIMIT_US": 135,
                "F103_GUIDE_KW_YAW_Q4": 18.0,
            }
            affected, diffs, warnings = ps.write_header_updates(proposed, root=tmp)
            self.assertEqual(affected, ["f103", "h750"])
            self.assertTrue(any("Kw_yaw > 15" in w for w in warnings))
            self.assertGreaterEqual(len(diffs), 4)

            # Verify cross-header trigger synchronization
            auto_h = (tmp / "common/auto_record.h").read_text(encoding="utf-8")
            ctrl_h = (tmp / "f103/control_mode.h").read_text(encoding="utf-8")
            guide_h = (tmp / "h750/guidance.h").read_text(encoding="utf-8")
            self.assertIn('#define DART_AUTO_THRESHOLD_MG 4500u', auto_h)
            self.assertIn('#define DART_AUTO_THRESHOLD_TEXT "4.500g(X)"', auto_h)
            self.assertNotIn('F103_TRIGGER_AXIS_LSB', ctrl_h)
            affected, _, _ = ps.write_header_updates({'DART_AUTO_HOLD_US': 25}, root=tmp)
            self.assertEqual(affected, ['f103', 'h750'])
            self.assertIn('#define F103_GUIDE_KW_YAW_Q4 288', ctrl_h)
            self.assertIn('#define F103_ROLL_ANGLE_KP_Q8 544', ctrl_h)
            self.assertIn('#define F103_ROLL_KP_Q4 6', ctrl_h)
            self.assertIn('#define F103_ROLL_KD_Q8 2', ctrl_h)
            self.assertIn('#define F103_YAW_HOLD_ANGLE_KP_Q8  2560', ctrl_h)
            self.assertIn('#define F103_YAW_DAMP_KD_Q8        384', ctrl_h)
            self.assertIn('#define F103_YAW_HOLD_ACC_KD_Q8    6', ctrl_h)
            self.assertIn('#define F103_YAW_HOLD_KI_Q4        400', ctrl_h)
            self.assertIn('#define F103_YAW_HOLD_INT_LIMIT_US 70', ctrl_h)
            self.assertIn('#define F103_YAW_DAMP_LIMIT_US     135', ctrl_h)
            self.assertIn('#define GUIDE_LOS_R         2.5e-4f', guide_h)
            # Original inline comments remain intact
            self.assertIn("Kθ，单位 µs/°，Q8", ctrl_h)
            self.assertIn("单位1/16倍", (tmp / "h750/camera_exposure.h").read_text(encoding="utf-8"))

            # Round-trip readback matches proposed values
            reloaded = ps.read_current_values(tmp)
            for k, v in proposed.items():
                self.assertAlmostEqual(float(reloaded[k]), float(v), places=3, msg=f"Mismatch on {k}")

    def test_validation_rejects_unsafe_values(self):
        _, errors, _ = ps.validate_values({"DART_CAMERA_EXPOSURE_US": 999999})
        self.assertTrue(errors)
        _, errors2, _ = ps.validate_values({"DART_DET_SMALL_AREA_MIN": 12, "DART_DET_AREA_MIN": 10})
        self.assertTrue(errors2)
        _, errors3, warnings = ps.validate_values({"GUIDE_LOS_Q_ACC": 0.2, "F103_GUIDE_KW_YAW_Q4": 18.0})
        self.assertFalse(errors3)
        self.assertGreaterEqual(len(warnings), 2)


class ParamTunerServerTests(unittest.TestCase):
    def _dispatch(self, module, method: str, path: str, body: dict | None = None):
        import io

        payload = json.dumps(body).encode("utf-8") if body is not None else b""
        headers = f"{method} {path} HTTP/1.1\r\nHost: 127.0.0.1\r\n"
        if body is not None:
            headers += f"Content-Type: application/json\r\nContent-Length: {len(payload)}\r\n"
        raw_req = headers.encode("ascii") + b"\r\n" + payload

        class _FakeSocket:
            def __init__(self, data: bytes):
                self._r = io.BytesIO(data)
                self._w = io.BytesIO()

            def makefile(self, mode: str, *_args, **_kwargs):
                return self._r if "r" in mode else self._w

            def sendall(self, b: bytes):
                self._w.write(b)

            def close(self):
                pass

        sock = _FakeSocket(raw_req)
        module.TunerHandler(sock, ("127.0.0.1", 0), None)
        raw_resp = sock._w.getvalue()
        head, _, resp_body = raw_resp.partition(b"\r\n\r\n")
        status_code = int(head.splitlines()[0].split()[1])
        return status_code, resp_body

    def test_http_endpoints_serve_ui_assets_and_preview(self):
        with tempfile.TemporaryDirectory() as td:
            fake_backup_root = Path(td) / "backups"
            for name, mod in (("win", pt_win), ("macos", pt_macos)):
                with self.subTest(variant=name):
                    old_backup_root = mod.BACKUP_ROOT
                    mod.BACKUP_ROOT = fake_backup_root
                    try:
                        code, html_bytes = self._dispatch(mod, "GET", "/")
                        self.assertEqual(code, 200)
                        html = html_bytes.decode("utf-8")
                        self.assertIn("DART", html)
                        self.assertIn("dart-logo-ui@2x.png", html)
                        self.assertIn("dart-logo-white.png", html)

                        for asset in ("dart-logo-ui@2x.png", "dart-logo-white.png"):
                            code, png = self._dispatch(mod, "GET", f"/assets/{asset}")
                            self.assertEqual(code, 200)
                            self.assertTrue(png.startswith(b"\x89PNG"))

                        code, state_bytes = self._dispatch(mod, "GET", "/api/state")
                        self.assertEqual(code, 200)
                        state = json.loads(state_bytes.decode("utf-8"))
                        self.assertEqual(len(state["categories"]), 3)
                        self.assertEqual(len(state["parameters"]), len(ps.PARAMETERS))
                        self.assertIn("f103", state["manifests"])
                        self.assertIn("h750", state["manifests"])

                        code, prev_bytes = self._dispatch(mod, "POST", "/api/preview", {"values": {"GUIDE_KQ": 9.5}})
                        self.assertEqual(code, 200)
                        prev = json.loads(prev_bytes.decode("utf-8"))
                        self.assertTrue(prev["ok"])
                        self.assertEqual(prev["affected"], ["h750"])
                        self.assertEqual(len(prev["diffs"]), 1)
                        self.assertIn("9.5f", prev["diffs"][0]["diff"])
                    finally:
                        mod.BACKUP_ROOT = old_backup_root

    def test_macos_ioreg_usb_parser_detects_dap_dfu_and_msc(self):
        sample = """
+-o DartDAP@01100000  <class IOUSBHostDevice>
  | {
  |   "USB Product Name" = "AT32 CMSIS-DAP"
  |   "idVendor" = 11836
  |   "idProduct" = 20513
  | }
+-o STM32 BOOTLOADER@01200000  <class IOUSBHostDevice>
  | {
  |   "USB Product Name" = "STM32  BOOTLOADER"
  |   "idVendor" = 1155
  |   "idProduct" = 57105
  | }
"""
        parsed = pt_macos._parse_macos_ioreg_usb(sample)
        self.assertTrue(parsed["f103_dap"])
        self.assertEqual(parsed["f103_label"], "AT32 CMSIS-DAP")
        self.assertTrue(parsed["h750_dfu"])
        self.assertFalse(parsed["h750_msc"])

        msc_sample = """
+-o DART_CAM@01200000  <class IOUSBHostDevice>
  | {
  |   "USB Product Name" = "STM32 Mass Storage"
  |   "idVendor" = 1155
  |   "idProduct" = 22304
  | }
"""
        msc = pt_macos._parse_macos_ioreg_usb(msc_sample)
        self.assertFalse(msc["h750_dfu"])
        self.assertTrue(msc["h750_msc"])


if __name__ == "__main__":
    unittest.main()
