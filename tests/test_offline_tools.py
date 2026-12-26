"""Regression tests for offline exports and validation; no hardware is used."""
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
import csv
import io
import json
import struct
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from decode_log import CSV_FIELDS, GUIDE, ROLL, decode_file
from validate_capture import main, validate
from wire import encode


class OfflineToolsTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.log = self.root/'IMU.DLG'
        self.out = self.root/'decoded'

    @staticmethod
    def packet(kind, payload, sequence=0):
        return encode(kind, sequence, struct.pack('<I', 5000)+payload)

    def write_log(self, samples=2, frames=0, final=('FINAL failed=0 csv_rows=2',), flags=15):
        packets = []
        for sequence in range(samples):
            sample = struct.pack('<III6hHHI', sequence, 1000+sequence*1000,
                                 0, 0, 0, 0, 0, 0, 1365, flags, 0, 0)
            packets.append(self.packet(16, sample, len(packets)))
        for index in range(frames):
            packets.append(self.packet(17, struct.pack('<III', index, 100, index), len(packets)))
        for event in final:
            packets.append(self.packet(19, event.encode('ascii'), len(packets)))
        self.log.write_bytes(b''.join(packets))

    def read_csv(self, name):
        with (self.out/name).open(encoding='utf-8-sig', newline='') as stream:
            reader = csv.DictReader(stream)
            return reader.fieldnames, list(reader)

    @staticmethod
    def fake_cv2(count=1, opened=True, fail_read=False):
        cap = mock.Mock()
        cap.isOpened.return_value = opened
        cap.get.return_value = 25.0
        cap.read.side_effect = (RuntimeError('decode failure') if fail_read else
                               [(True, SimpleNamespace(shape=(240, 320, 3)))]*count+[(False, None)])
        module = SimpleNamespace(VideoCapture=mock.Mock(return_value=cap),
                                 CAP_PROP_FPS=5, error=RuntimeError)
        return module, cap

    def test_reused_output_replaces_every_empty_table(self):
        self.write_log(frames=1)
        sync = self.packet(18, struct.pack('<III', 1000, 900, 1100), 20)
        self.log.write_bytes(self.log.read_bytes()+sync+self.roll_packet()+self.guide_packet())
        decode_file(self.log, self.out)
        for name in CSV_FIELDS:
            self.assertTrue(self.read_csv(name)[1])
        self.write_log(samples=0, frames=0)
        summary = decode_file(self.log, self.out)
        self.assertEqual(summary['imu_samples'], 0)
        for name, fields in CSV_FIELDS.items():
            self.assertEqual(self.read_csv(name), (list(fields), []))

    def guide_packet(self, cap_us=850000, ab_state=2, flags=0x4B, version=1):
        payload=GUIDE.pack(cap_us, 2500, 5100, 5050, 11250, 2150, -45, -120, 2000, ab_state, flags, version, 0)
        return self.packet(21, payload)

    def test_guide_log_decode_and_malformed(self):
        self.write_log()
        self.log.write_bytes(self.log.read_bytes()+self.guide_packet()+
                             self.guide_packet(version=2)+self.guide_packet(ab_state=9)+self.packet(21, b'bad'))
        result=decode_file(self.log,self.out)
        self.assertEqual(result['guide_frames'], 1)
        self.assertEqual(result['crc_or_format_errors'], 3)
        row=self.read_csv('guide.csv')[1][0]
        self.assertEqual(row['capture_s'], '0.85')
        self.assertEqual(row['ab_state'], 'running')
        self.assertEqual(row['pn_mode'], 'True')
        self.assertEqual(row['lam_dot_hat_dps'], '11.25')
        self.assertEqual(row['ay_cmd_mps2'], '2.15')

    def roll_packet(self, seq=0, edge=1500, status=2, mode=1, version=1):
        payload=ROLL.pack(seq, 1000+seq*1000, edge, 0xfffffc18, -2500000, -120, 503, -8, -10,
                          1369,1435,1490,1501,1379,1445,1500,1511,
                          576,7,3,225,10000,1,mode,15,version,status)
        return self.packet(20, payload)

    def test_roll_clock_gap_and_unknown_latch(self):
        self.write_log()
        self.log.write_bytes(self.log.read_bytes()+self.roll_packet()+
                             self.roll_packet(seq=40, edge=41500, status=1, mode=2))
        result=decode_file(self.log,self.out)
        self.assertEqual(result['roll_frames'],2)
        self.assertEqual(result['roll_period_gaps'],1)
        self.assertEqual(result['roll_uncertain_latches'],1)
        self.assertEqual(result['roll_unmatched_imu'],1)
        a,b=self.read_csv('roll.csv')[1]
        self.assertEqual(a['time_from_launch_s'],'0.0025')
        self.assertEqual(a['roll_deg'],'-2.5')
        self.assertEqual(a['common_us'],'-10.0')
        self.assertEqual(a['imu_match'],'True')
        self.assertEqual(b['common_us'],'')
        self.assertEqual(b['mode'],'guide')
        self.assertEqual(b['period_gap'],'True')

    def test_legacy_and_malformed_roll_logs(self):
        self.write_log()
        self.assertEqual(decode_file(self.log,self.out)['roll_frames'],0)
        self.log.write_bytes(self.log.read_bytes()+self.roll_packet(version=2)+
                             self.roll_packet(mode=99)+self.packet(20,b'short'))
        result=decode_file(self.log,self.out)
        self.assertEqual(result['crc_or_format_errors'],3)
        self.assertEqual(result['roll_frames'],0)

    def test_validation_does_not_read_old_csv_rows(self):
        self.write_log(samples=2, frames=1)
        validate(self.log, self.out, 'log-only')
        self.write_log(samples=0)
        result = validate(self.log, self.out, 'log-only')
        self.assertIsNone(result['imu_intervals_us'])
        self.assertIsNone(result['frame_intervals_us'])
        self.assertFalse(result['integrity_pass'])
        self.assertIn('No IMU samples', result['failure_reasons'])

    def test_missing_video_fails_paired_mode(self):
        self.write_log(frames=1)
        result = validate(self.log, self.out)
        self.assertFalse(result['integrity_pass'])
        self.assertEqual(result['validation_mode'], 'paired')
        self.assertEqual(result['video_decode'], 'MISSING')

    def test_event_only_log_fails_both_modes(self):
        self.write_log(samples=0)
        for mode in ('paired', 'log-only'):
            with self.subTest(mode=mode):
                self.assertFalse(validate(self.log, self.out, mode)['integrity_pass'])

    def test_log_only_pass_is_explicit_and_does_not_import_video_backend(self):
        self.write_log()
        with mock.patch.dict(sys.modules, {'cv2': None}):
            result = validate(self.log, self.out, 'log-only')
        self.assertTrue(result['integrity_pass'])
        self.assertEqual(result['video_decode'], 'NOT RUN: log-only mode')
        self.assertFalse(result['video_validation_performed'])

    def test_final_status_uses_last_complete_marker(self):
        for events, expected in (
            (('FINAL failed=0', 'FINAL failed=1'), False),
            (('FINAL failed=1', 'FINAL failed=0 csv_rows=2'), True),
            (('FINAL failed=01',), False),
            (('FINAL failed=0garbage',), False),
            ((), False),
        ):
            with self.subTest(events=events):
                self.write_log(final=events)
                self.assertEqual(validate(self.log, self.out, 'log-only')['integrity_pass'], expected)

    def test_missing_video_dependency_does_not_pass(self):
        self.write_log(frames=1)
        (self.root/'VIDEO.AVI').write_bytes(b'fixture')
        with mock.patch.dict(sys.modules, {'cv2': None}):
            result = validate(self.log, self.out)
        self.assertFalse(result['integrity_pass'])
        self.assertEqual(result['video_decode'], 'NOT RUN: install opencv-python')

    def test_matching_video_passes_and_releases_capture(self):
        self.write_log(frames=1)
        (self.root/'VIDEO.AVI').write_bytes(b'fixture')
        cv2, cap = self.fake_cv2()
        with mock.patch.dict(sys.modules, {'cv2': cv2}):
            result = validate(self.log, self.out)
        self.assertTrue(result['integrity_pass'])
        self.assertEqual(result['decoded_frames'], 1)
        cap.release.assert_called_once()
        stored = json.loads((self.out/'capture_validation.json').read_text(encoding='utf-8'))
        self.assertEqual(stored['integrity_pass'], result['integrity_pass'])
        self.assertEqual(stored['decoded_frames'], result['decoded_frames'])

    def test_mismatching_empty_unopened_or_unreadable_video_fails(self):
        self.write_log(frames=1)
        (self.root/'VIDEO.AVI').write_bytes(b'fixture')
        for kwargs in ({'count': 2}, {'count': 0}, {'opened': False}, {'fail_read': True}):
            with self.subTest(kwargs=kwargs):
                cv2, cap = self.fake_cv2(**kwargs)
                with mock.patch.dict(sys.modules, {'cv2': cv2}):
                    result = validate(self.log, self.out)
                self.assertFalse(result['integrity_pass'])
                self.assertEqual(result['video_decode'], 'FAIL')
                cap.release.assert_called_once()

    def test_no_frame_records_fails_even_when_video_exists(self):
        self.write_log(frames=0)
        (self.root/'VIDEO.AVI').write_bytes(b'fixture')
        cv2, _ = self.fake_cv2()
        with mock.patch.dict(sys.modules, {'cv2': cv2}):
            result = validate(self.log, self.out)
        self.assertFalse(result['integrity_pass'])
        self.assertIn('No video frame records', result['failure_reasons'])

    def test_existing_log_integrity_checks_still_fail(self):
        for flags, reason in ((0, 'invalid sensor flags'), (31, 'SPI errors'), (47, 'late acquisition')):
            with self.subTest(flags=flags):
                self.write_log(flags=flags)
                result = validate(self.log, self.out, 'log-only')
                self.assertFalse(result['integrity_pass'])
                self.assertTrue(any(reason in item for item in result['failure_reasons']))
        self.write_log()
        self.log.write_bytes(self.log.read_bytes()+b'\x01')
        self.assertFalse(validate(self.log, self.out, 'log-only')['integrity_pass'])

    def test_cli_exit_codes_and_report(self):
        self.write_log()
        base = [sys.executable, '-B', str(ROOT/'tools/validate_capture.py'), str(self.log),
                '--out', str(self.out)]
        for extra, expected in ((['--mode', 'log-only'], 0), ([], 1)):
            with self.subTest(extra=extra):
                result = subprocess.run(base+extra, capture_output=True, text=True, check=False)
                self.assertEqual(result.returncode, expected, result.stderr)
                self.assertEqual(json.loads(result.stdout)['integrity_pass'], expected == 0)
        result = subprocess.run(base+['--mode', 'invalid'], capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 2)
        self.log.unlink()
        result = subprocess.run(base, capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 2)
        self.assertIn('error', json.loads(result.stderr))
        self.assertNotIn('Traceback', result.stderr)

    def test_invalid_api_mode_and_main_io_error(self):
        with self.assertRaises(ValueError):
            validate(self.log, self.out, 'invalid')
        stderr = io.StringIO()
        with redirect_stderr(stderr), redirect_stdout(io.StringIO()):
            self.assertEqual(main([str(self.log), '--out', str(self.out)]), 2)
        self.assertIn('error', json.loads(stderr.getvalue()))


if __name__ == '__main__':
    unittest.main()
