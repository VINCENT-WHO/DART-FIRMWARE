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
import param_tuner as pt  # noqa: E402


class ParamSchemaTests(unittest.TestCase):
    def test_reads_all_real_repo_parameters(self):
        vals = ps.read_current_values(ROOT)
        self.assertEqual(len(vals), len(ps.PARAMETERS))
        self.assertEqual(vals["DART_CAMERA_EXPOSURE_US"], 2400)
        self.assertAlmostEqual(vals["DART_CAMERA_GAIN_RAW"], 4.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_LOS_Q_ACC"], 10.0, places=3)
        self.assertAlmostEqual(vals["GUIDE_LOS_R"], 1.0, places=3)
        self.assertAlmostEqual(vals["F103_ROLL_KP_Q4"], 1.5, places=3)
        self.assertAlmostEqual(vals["F103_GUIDE_TEST_WZ10"], -200.0, places=2)
        self.assertEqual(vals["F103_NEUTRAL_US_3"], 1500)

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
                "F103_ROLL_KP_Q4": 2.0,
                "F103_GUIDE_TEST_WZ10": -120.0,
                "F103_GUIDE_TEST": 1,
            }
            affected, diffs, warnings = ps.write_header_updates(proposed, root=tmp)
            self.assertEqual(affected, ["f103", "h750"])
            self.assertTrue(any("F103_GUIDE_TEST=1" in w for w in warnings))
            self.assertGreaterEqual(len(diffs), 4)

            # Verify cross-header trigger synchronization
            auto_h = (tmp / "common/auto_record.h").read_text(encoding="utf-8")
            ctrl_h = (tmp / "f103/control_mode.h").read_text(encoding="utf-8")
            guide_h = (tmp / "h750/guidance.h").read_text(encoding="utf-8")
            self.assertIn('#define DART_AUTO_THRESHOLD_MG 4500u', auto_h)
            self.assertIn('#define DART_AUTO_THRESHOLD_TEXT "4.500g(X)"', auto_h)
            self.assertIn('#define F103_TRIGGER_AXIS_LSB 6144', ctrl_h)
            self.assertIn('#define F103_GUIDE_TEST_WZ10 (-1200)', ctrl_h)
            self.assertIn('#define GUIDE_LOS_R         2.5e-4f', guide_h)
            # Original inline comments remain intact
            self.assertIn("等效原物理增益", ctrl_h)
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
        _, errors3, warnings = ps.validate_values({"GUIDE_AFTER_DONE": 1, "F103_GUIDE_KW_YAW_Q4": 18.0})
        self.assertFalse(errors3)
        self.assertGreaterEqual(len(warnings), 2)


class ParamTunerServerTests(unittest.TestCase):
    def _dispatch(self, method: str, path: str, body: dict | None = None):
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
        pt.TunerHandler(sock, ("127.0.0.1", 0), None)
        raw_resp = sock._w.getvalue()
        head, _, resp_body = raw_resp.partition(b"\r\n\r\n")
        status_code = int(head.splitlines()[0].split()[1])
        return status_code, resp_body

    def test_http_endpoints_serve_ui_assets_and_preview(self):
        code, html_bytes = self._dispatch("GET", "/")
        self.assertEqual(code, 200)
        html = html_bytes.decode("utf-8")
        self.assertIn("DART", html)
        self.assertIn("dart-logo-ui@2x.png", html)
        self.assertIn("dart-logo-white.png", html)

        for asset in ("dart-logo-ui@2x.png", "dart-logo-white.png"):
            code, png = self._dispatch("GET", f"/assets/{asset}")
            self.assertEqual(code, 200)
            self.assertTrue(png.startswith(b"\x89PNG"))

        code, state_bytes = self._dispatch("GET", "/api/state")
        self.assertEqual(code, 200)
        state = json.loads(state_bytes.decode("utf-8"))
        self.assertEqual(len(state["categories"]), 3)
        self.assertEqual(len(state["parameters"]), len(ps.PARAMETERS))
        self.assertIn("f103", state["manifests"])
        self.assertIn("h750", state["manifests"])

        code, prev_bytes = self._dispatch("POST", "/api/preview", {"values": {"GUIDE_KQ": 9.5}})
        self.assertEqual(code, 200)
        prev = json.loads(prev_bytes.decode("utf-8"))
        self.assertTrue(prev["ok"])
        self.assertEqual(prev["affected"], ["h750"])
        self.assertEqual(len(prev["diffs"]), 1)
        self.assertIn("9.5f", prev["diffs"][0]["diff"])


if __name__ == "__main__":
    unittest.main()
