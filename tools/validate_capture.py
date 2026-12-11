"""Validate paired DLG/AVI files, or explicitly validate only a DLG log."""
from pathlib import Path
import argparse
import csv
import json
import statistics
import sys

from decode_log import decode_file


def rows(path):
    if not path.exists():
        return []
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def intervals(data, key):
    stamps = [int(row[key]) for row in data]
    delta = [(b-a) % 2**32 for a, b in zip(stamps, stamps[1:])]
    if not delta:
        return None
    return {'min': min(delta), 'median': statistics.median(delta), 'max': max(delta),
            'mean': statistics.mean(delta),
            'measured_hz': 1e6*len(delta)/sum(delta) if sum(delta) else None}


def validate(log, out, mode='paired'):
    if mode not in ('paired', 'log-only'):
        raise ValueError('Validation mode must be paired or log-only')
    log, out = Path(log), Path(out)
    result = decode_file(log, out)
    imu, frames = rows(out/'imu.csv'), rows(out/'frames.csv')
    result['validation_mode'] = mode
    result['imu_intervals_us'] = intervals(imu, 'f1_time_us')
    result['frame_intervals_us'] = intervals(frames, 'h7_frame_end_us')
    for field in ('gyro_fresh', 'accel_fresh', 'spi_error', 'late'):
        result[field+'_count'] = sum(row[field] == 'True' for row in imu)
    result['invalid_imu_samples'] = sum(
        row['gyro_valid'] != 'True' or row['accel_valid'] != 'True' for row in imu)
    result['session_success'] = result['final_failed'] == 0

    reasons = []
    if not result['session_closed_marker']:
        reasons.append('Missing valid FINAL event')
    elif not result['session_success']:
        reasons.append('Final session status reports failure')
    if not imu:
        reasons.append('No IMU samples')
    for field, message in (
        ('truncated_tail', 'Truncated log tail'),
        ('crc_or_format_errors', 'Log has CRC or format errors'),
        ('imu_sequence_gaps', 'IMU sequence has gaps'),
        ('spi_error_count', 'IMU samples report SPI errors'),
        ('late_count', 'IMU samples report late acquisition'),
        ('invalid_imu_samples', 'IMU samples have invalid sensor flags'),
    ):
        if result[field]:
            reasons.append(message)

    video = log.parent/'VIDEO.AVI' if log.name.upper() == 'IMU.DLG' else log.with_suffix('.AVI')
    result['video_path'] = str(video)
    result['video_validation_performed'] = False
    if mode == 'log-only':
        result['video_decode'] = 'NOT RUN: log-only mode'
    else:
        if not frames:
            reasons.append('No video frame records')
        if not video.is_file():
            result['video_decode'] = 'MISSING'
            reasons.append('Paired AVI file is missing')
        else:
            try:
                import cv2
            except ImportError:
                result['video_decode'] = 'NOT RUN: install opencv-python'
                reasons.append('Video verification requires opencv-python')
            else:
                result['video_validation_performed'] = True
                count, dimensions = 0, set()
                cap = None
                try:
                    cap = cv2.VideoCapture(str(video))
                    if not cap.isOpened():
                        raise ValueError('Cannot open paired AVI file')
                    result['avi_header_fps'] = cap.get(cv2.CAP_PROP_FPS)
                    while True:
                        ok, frame = cap.read()
                        if not ok:
                            break
                        dimensions.add((frame.shape[1], frame.shape[0]))
                        count += 1
                    result['video_decode'] = 'PASS' if count == len(frames) and count > 0 else 'FAIL'
                    if result['video_decode'] != 'PASS':
                        reasons.append(f'Decoded video frame count {count} does not match '
                                       f'{len(frames)} logged frames, or video is empty')
                except (ValueError, OSError, getattr(cv2, 'error', RuntimeError)) as error:
                    result['video_decode'] = 'FAIL'
                    reasons.append('Video verification failed: '+str(error))
                finally:
                    if cap is not None:
                        cap.release()
                result['decoded_frames'] = count
                result['dimensions'] = sorted(dimensions)

    result['failure_reasons'] = reasons
    result['integrity_pass'] = not reasons
    (out/'capture_validation.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--mode', choices=('paired', 'log-only'), default='paired',
                        help='paired checks both log and video; log-only skips video explicitly')
    args = parser.parse_args(argv)
    try:
        result = validate(args.log, args.out, args.mode)
    except (OSError, ValueError) as error:
        print(json.dumps({'error': str(error)}, ensure_ascii=False), file=sys.stderr)
        return 2
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result['integrity_pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
