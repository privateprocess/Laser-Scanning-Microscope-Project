"""Tests of the Python client against scripted firmware replies (no hardware)."""
import csv
import io
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import microscope
from microscope import (DisconnectedError, FocusCalibration, FocusSweep, Image, Microscope,
                        Position, ProtocolError, ScanInfo, Status, analyze_s_curve)


class SerialFake:
    """Replays a transcript in small fragments, with empty (timed-out) reads."""

    def __init__(self, transcript, fragment=3):
        self.data = bytearray(transcript.encode('ascii'))
        self.writes = []
        self.fragment = fragment
        self.reads = 0
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, size):
        self.reads += 1
        if self.reads % 4 == 0:
            return b''
        size = min(size, self.fragment)
        result = bytes(self.data[:size])
        del self.data[:size]
        return result

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        self.closed = True


def run_cli(scope, line):
    """Run one interactive-prompt command; return what it printed."""
    args = microscope._parser(interactive=True).parse_args(line.split())
    with patch('sys.stdout', new_callable=io.StringIO) as output:
        microscope._execute(scope, args)
    return output.getvalue()


def client(transcript):
    transport = SerialFake(transcript)
    return Microscope(transport=transport, timeout=1), transport


TLM = ('TLM MS=1234 SX=10 T=0.12 F=-488.4 FES=2048.5 FES_MIN=2040 FES_MAX=2057 N=250 '
       'LOCK=1 LOST=0 OVR=0 STATE=BUSY PROG=3\n')


def s_curve(code, surface=2000):
    """Synthetic FES: -10 counts/code near focus, peaks of +/-200 at +/-20 codes."""
    d = code - surface
    if abs(d) <= 20:
        return 2048 - 10 * d
    if abs(d) <= 60:
        return 2048 - math.copysign(200, d) * (60 - abs(d)) / 40
    return 2048


class ProtocolTests(unittest.TestCase):
    def test_moves_and_position(self):
        scope, serial = client(
            'READY 3\nPONG 3\nPOS SX=0 T=0.12 F=-500.12\n'
            'OK MOVE_ABS\nDONE MOVE_ABS 0 SX=10 T=-100.0244 F=-200\n'
            'OK MOVE_REL\nDONE MOVE_REL 0 SX=8.75 T=-100.0244 F=-200\n'
            'OK MOVE_ABS\nDONE MOVE_ABS 13 SX=8.75 T=-100.0244 F=-200\n'
            'OK ADC\nDONE ADC 0 123 123\n')
        self.assertEqual(scope.ping(), 3)
        self.assertEqual(scope.position(), Position(0, 0.12, -500.12))
        self.assertEqual(scope.move_abs(sx=10, t=-100, f=-200, speed=100),
                         (Status.COMPLETED, Position(10, -100.0244, -200)))
        self.assertEqual(scope.move_rel(sx=-1.25, speed=100)[1].stage_x_um, 8.75)
        self.assertEqual(scope.move_abs(f=-100)[0], Status.FOCUS_LOCKED)
        self.assertEqual(scope.read_adc(), (Status.COMPLETED, 123, 123))
        self.assertEqual(serial.writes, [
            b'PING\n', b'POS\n', b'MOVE_ABS SX=10 T=-100 F=-200 SPEED=100\n',
            b'MOVE_REL SX=-1.25 SPEED=100\n', b'MOVE_ABS F=-100\n', b'ADC\n'])

    def test_move_arguments_checked_before_sending(self):
        scope, serial = client('')
        for kwargs in ({}, {'sx': 1}, {'t': 1, 'speed': 100}, {'f': math.nan}):
            with self.assertRaises(ValueError):
                scope.move_abs(**kwargs)
        self.assertEqual(serial.writes, [])

    def test_old_firmware_is_reported(self):
        scope, _ = client('PONG 2\n')
        with self.assertRaisesRegex(ProtocolError, 'reflash'):
            scope.ping()

    def test_scan_streams_pixels_then_fetch(self):
        transcript = ('OK SCAN\nP 0 1 -10\nP 1 2 -11\n' + TLM + 'P 2 3 -12\nP 5 6 -15\n'
                      'P 4 5 -14\nP 3 4 -13\nDONE SCAN 0 2 3 6 0 0\nBEGIN 0 2 3 6 0 0\n'
                      'SX 0 -1\nSX 1 1\nT 0 -10\nT 1 0\nT 2 10\n'
                      'P 0 1 -10\nP 1 2 -11\nP 2 3 -12\nP 3 4 -13\nP 4 5 -14\nP 5 6 -15\nEND\n')
        scope, serial = client(transcript)
        live, telemetry = [], []
        scope.on_pixel = lambda k, s, f: live.append(k)
        scope.on_telemetry = telemetry.append
        scope.start_scan(sx_extent_um=2, sx_step_um=2, t_extent_um=20, t_step_um=10,
                         sweep_hz=3, speed_um_s=100)
        info = scope.wait_scan()
        self.assertEqual(live, [0, 1, 2, 5, 4, 3])  # zigzag order arrives as-is
        self.assertEqual(scope.pixels[4], (5, -14))
        self.assertEqual(telemetry[0].progress, 3)
        image = scope.fetch()
        self.assertEqual(image.info, info)
        self.assertEqual(image.stage_x_um, [-1, 1])
        self.assertEqual(image.tracking_um, [-10, 0, 10])
        self.assertEqual(image.signal, [[1, 2, 3], [4, 5, 6]])
        self.assertEqual(image.focus_um, [[-10, -11, -12], [-13, -14, -15]])
        self.assertEqual(live, [0, 1, 2, 5, 4, 3])  # FETCH records are not live pixels
        self.assertEqual(serial.writes[0],
                         b'SCAN SX=2 SX_STEP=2 T=20 T_STEP=10 HZ=3 SPEED=100 ORIGIN=CENTER RETURN=1\n')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'image.csv'
            image.save_csv(path)
            rows = list(csv.reader(io.StringIO(path.read_text())))
            self.assertEqual(rows[0], ['stage_x_um', 'tracking_um', 'signal', 'focus_um', 'height_um'])
            self.assertEqual(list(map(float, rows[-1])), [1, 10, 6, -15, -15])

    def test_stop_preserves_partial_image(self):
        scope, serial = client('OK STOP\nDONE SCAN 8 1 2 1 0.3125 0\n'
                               'BEGIN 8 1 2 1 0.3125 0\nSX 0 0\nT 0 0\nT 1 1\n'
                               'P 0 9 -1\nP 1 nan nan\nEND\n')
        scope.stop()
        self.assertEqual(scope.wait_scan().status, Status.CANCELLED)
        image = scope.fetch()
        self.assertTrue(math.isnan(image.signal[0][1]) and math.isnan(image.focus_um[0][1]))
        self.assertEqual(serial.writes[0], b'STOP\n')

    def test_busy_no_retry(self):
        scope, serial = client('ERR BUSY\n')
        with self.assertRaises(ProtocolError):
            scope.move_rel(sx=1, speed=100)
        self.assertEqual(serial.writes, [b'MOVE_REL SX=1 SPEED=100\n'])

    def test_blank_lines_during_scan_and_fetch(self):
        transcript = ('READY 3\nOK SCAN\nP 0 123 -5\nDONE SCAN 0 1 1 1 0 0\n'
                      'BEGIN 0 1 1 1 0 0\nSX 0 0\nT 0 0\nP 0 123 -5\nEND\n')
        # Fragmented CRLF and blank/whitespace-only lines around replies.
        transcript = '\r\n \t\r\n' + transcript.replace('\n', '\r\n\n \t\r\n')
        scope, serial = client(transcript)
        scope.start_scan(sx_extent_um=0, sx_step_um=10, t_extent_um=0, t_step_um=10,
                         sweep_hz=1, speed_um_s=50)
        info = scope.wait_scan()
        image = scope.fetch()
        self.assertEqual(info, image.info)
        self.assertEqual(image.signal, [[123]])
        self.assertEqual(len(serial.writes), 2)

    def test_blank_lines_do_not_hide_errors_or_extend_timeout(self):
        for reply in ['ERR BUSY\n', 'DONE ADC 0 0 0\n']:
            scope, serial = client('\n\r\n' + reply)
            with self.assertRaises(ProtocolError):
                scope.ping()
            self.assertEqual(serial.writes, [b'PING\n'])
        scope, serial = client('\n \t\r\n' * 10)
        scope.timeout = 0.005
        with self.assertRaises(TimeoutError):
            scope.ping()

    def test_reject_injection_before_writing(self):
        scope, serial = client('')
        for command in ['ADC\nMOVE_REL T=1', 'a' * 256]:
            with self.assertRaises(ValueError):
                scope.send(command)
        self.assertEqual(serial.writes, [])

    def test_fetch_rejects_bad_records(self):
        for transcript in ['BEGIN 0 1 1 1 0 0\nSX 0 0\nT 0 0\nP 1 9 0\nEND\n',  # wrong index
                           'BEGIN 8 1 1 1 0 0\nSX 0 0\nT 0 0\nP 0 nan nan\nEND\n',  # count
                           'BEGIN 0 1 1 1 0 0\nSX 0 0\nT 0 0\nP 0 9\nEND\n',  # no focus
                           'BEGIN 0 1 1 1 0 0\nSX zero 0\n']:
            scope, _ = client(transcript)
            with self.assertRaises(ProtocolError):
                scope.fetch()

    def test_timeout_does_not_retry(self):
        scope, serial = client('OK MOVE_REL\nDONE MOVE_REL')
        scope.timeout = 0.005
        with self.assertRaises(TimeoutError):
            scope.move_rel(sx=1, speed=100)
        self.assertEqual(len(serial.writes), 1)

    def test_immediate_replies_use_the_short_timeout(self):
        scope, _ = client('')
        scope.timeout, scope.reply_timeout = 100, 0.01
        start = time.monotonic()
        for command in (scope.ping, scope.status, scope.position, scope.read_adc, scope.lock):
            with self.assertRaises(TimeoutError):
                command()
        self.assertLess(time.monotonic() - start, 5)

    def test_serial_errors_are_disconnects(self):
        for method in ('read', 'write'):
            scope, serial = client('PONG 3\n')
            with patch.object(serial, method, side_effect=OSError(5, 'Input/output error')):
                with self.assertRaises(DisconnectedError):
                    scope.ping()

    def test_malformed_replies_are_protocol_errors(self):
        for reply in ['OK MOVE_ABS\nDONE MOVE_ABS zero SX=0 T=0 F=0\n',
                      'OK MOVE_ABS\nDONE MOVE_ABS 0 SX=x T=0 F=0\n',
                      'OK MOVE_ABS\nDONE MOVE_ABS 99 SX=0 T=0 F=0\n',
                      'OK MOVE_ABS\nDONE MOVE_ABS 0 T=0 SX=0 F=0\n',
                      'OK MOVE_ABS\nTLM MS=1\nDONE MOVE_ABS 0 SX=0 T=0 F=0\n',
                      'OK MOVE_ABS\nP 1 2\nDONE MOVE_ABS 0 SX=0 T=0 F=0\n',
                      'OK MOVE_ABS\nDONE MOVE_ABS 0\n']:
            scope, _ = client(reply)
            with self.assertRaises(ProtocolError):
                scope.move_abs(t=0)
        scope, _ = client('OK ADC\nDONE ADC 0 x nan\n')
        with self.assertRaises(ProtocolError):
            scope.read_adc()

    def test_scan_arguments(self):
        scope, serial = client('')
        with self.assertRaises(ValueError):
            scope.start_scan(sx_extent_um=1, sx_step_um=1, t_extent_um=1, t_step_um=1,
                             sweep_hz=1, speed_um_s=1, origin='MIDDLE')
        with self.assertRaises(ValueError):
            scope.start_scan(sx_extent_um=1, sx_step_um=1, t_extent_um=1, t_step_um=1,
                             sweep_hz=math.inf, speed_um_s=1)
        self.assertEqual(serial.writes, [])

    def test_timing_rejects_malformed_reply(self):
        for response in ['TIMING bad 1 2 3 4', 'TIMING adc_read -1 2 3 1',
                         'TIMING adc_read 35 40 3 4', 'TIMING adc_read x 40 3 1']:
            scope, _ = client(response + '\n')
            with self.assertRaises(ProtocolError):
                scope.scan_timing()


class ServoAndTelemetryTests(unittest.TestCase):
    SERVO = 'SERVO KP=0.03 KI=100 KD=0 SET=2048 LOST=150 SIGN=1 STATE={} RATE=5000\n'

    def test_lock_servo_stream(self):
        scope, serial = client('OK LOCK\n' + self.SERVO.format('LOCKED') + 'OK STREAM\n'
                               'OK LOCK\nERR CONFIG\n')
        scope.lock()
        settings = scope.servo(kp=0.03, sign=1)
        self.assertEqual((settings.kp, settings.ki, settings.sign, settings.state, settings.rate_hz),
                         (0.03, 100, 1, 'LOCKED', 5000))
        scope.stream(20)
        scope.unlock()
        with self.assertRaisesRegex(ProtocolError, 'ERR CONFIG'):
            scope.lock()
        self.assertEqual(serial.writes, [b'LOCK 1\n', b'SERVO KP=0.029999999999999999 SIGN=1\n',
                                         b'STREAM HZ=20\n', b'LOCK 0\n', b'LOCK 1\n'])

    def test_servo_arguments_checked(self):
        scope, serial = client('')
        for kwargs in ({'sign': 2}, {'lost': -1}, {'kp': math.nan}):
            with self.assertRaises(ValueError):
                scope.servo(**kwargs)
        for hz in (-1, 51):
            with self.assertRaises(ValueError):
                scope.stream(hz)
        self.assertEqual(serial.writes, [])

    def test_servo_reply_validated(self):
        for reply in ['SERVO KP=1\n', self.SERVO.format('FLYING'),
                      self.SERVO.replace('SIGN=1', 'SIGN=0').format('LOCKED')]:
            scope, _ = client(reply)
            with self.assertRaises(ProtocolError):
                scope.servo()

    def test_pump_dispatches_telemetry_and_reports_other_lines(self):
        scope, _ = client(TLM + 'DONE ADC 0 1 1\n' + TLM)
        seen, other = [], []
        scope.on_telemetry = seen.append
        scope.on_unsolicited = other.append
        scope.pump(0.2)
        self.assertEqual(len(seen), 2)
        self.assertEqual(other, ['DONE ADC 0 1 1'])
        tlm = seen[0]
        self.assertEqual((tlm.ms, tlm.stage_x_um, tlm.fes, tlm.fes_min, tlm.samples, tlm.locked,
                          tlm.state, tlm.progress), (1234, 10, 2048.5, 2040, 250, True, 'BUSY', 3))
        self.assertIs(scope.telemetry, seen[-1])

    def test_raw_console_command(self):
        scope, serial = client(TLM + 'OK MOVE_REL\n' + TLM + 'DONE MOVE_REL 0 SX=1 T=0 F=0\n')
        self.assertEqual(scope.raw('MOVE_REL SX=1 SPEED=100', wait_s=0.2),
                         ['OK MOVE_REL', 'DONE MOVE_REL 0 SX=1 T=0 F=0'])
        self.assertEqual(serial.writes, [b'MOVE_REL SX=1 SPEED=100\n'])

    def test_focus_sweep_collects_points(self):
        records = ''.join(f'W {i} {1900 + i} {-1000 * (1900 + i) / 4095:.6f} {s_curve(1900 + i)}\n'
                          for i in range(201))
        scope, serial = client('OK FSWEEP\n' + records + 'DONE FSWEEP 0 201 201\n')
        live = []
        scope.on_sweep_point = lambda i, code, um, fes: live.append(code)
        sweep = scope.focus_sweep(start_um=-463.98, end_um=-512.82, speed_um_s=100)
        self.assertEqual(sweep.status, Status.COMPLETED)
        self.assertEqual(len(sweep.codes), 201)
        self.assertEqual(live[:2], [1900, 1901])
        self.assertEqual(serial.writes, [b'FSWEEP F0=-463.98000000000002 F1=-512.82000000000005 '
                                         b'SPEED=100\n'])
        calibration = analyze_s_curve(sweep)
        self.assertAlmostEqual(calibration.setpoint, 2048, delta=1)
        self.assertAlmostEqual(calibration.slope_counts_per_code, -10, delta=0.01)
        # 0.2442 um per code, codes increase as focus goes down: +40.95 counts/um.
        self.assertAlmostEqual(calibration.slope_counts_per_um, 40.95, delta=0.05)
        self.assertAlmostEqual(calibration.zero_um, -1000 * 2000 / 4095, delta=0.05)
        self.assertEqual(calibration.sign, 1)
        self.assertAlmostEqual(calibration.amplitude, 196, delta=5)  # smoothed peaks

    def test_focus_sweep_rejects_bad_records(self):
        for transcript in ['OK FSWEEP\nW 1 1900 -1 2048\nDONE FSWEEP 0 1 1\n',  # out of order
                           'OK FSWEEP\nW 0 1900 -1 2048\nDONE FSWEEP 0 2 2\n']:  # count
            scope, _ = client(transcript)
            with self.assertRaises(ProtocolError):
                scope.focus_sweep(start_um=-1, end_um=-2, speed_um_s=1)
        scope, serial = client('')
        for kwargs in ({'start_um': 1, 'end_um': 1}, {'speed_um_s': 0}, {'end_um': math.nan}):
            with self.assertRaises(ValueError):
                scope.focus_sweep(**kwargs)
        self.assertEqual(serial.writes, [])


class CalibrationTests(unittest.TestCase):
    def sweep(self, codes, surface=2000, slope=-10):
        fes = [2048 + (slope / -10) * (s_curve(c, surface) - 2048) for c in codes]
        return FocusSweep(Status.COMPLETED, list(codes), [-1000 * c / 4095 for c in codes], fes)

    def test_reversed_sweep_and_opposite_polarity(self):
        calibration = analyze_s_curve(self.sweep(range(2100, 1899, -1), slope=10))
        self.assertAlmostEqual(calibration.slope_counts_per_code, 10, delta=0.01)
        self.assertEqual(calibration.sign, -1)
        gains = calibration.suggested_gains()
        self.assertAlmostEqual(gains['kp'], 0.01)
        self.assertAlmostEqual(gains['ki'], 2 * math.pi * 20 / 10)
        self.assertEqual(gains['sign'], -1)

    def test_no_s_curve(self):
        flat = FocusSweep(Status.COMPLETED, list(range(100)), [float(c) for c in range(100)],
                          [2048.0 + (c % 3) for c in range(100)])
        with self.assertRaisesRegex(ValueError, 'No S-curve'):
            analyze_s_curve(flat)
        with self.assertRaises(ValueError):
            analyze_s_curve(FocusSweep(Status.COMPLETED, [1, 2], [0, 1], [0, 100]))

    def test_height_corrects_focus_by_residual(self):
        calibration = FocusCalibration(setpoint=2048, slope_counts_per_um=40, slope_counts_per_code=-10,
                                       zero_um=-500, amplitude=200, capture_um=10)
        image = Image(ScanInfo(Status.COMPLETED, 1, 2, 2, 0, False), [0], [0, 1],
                      [[2048, 2088]], [[-500, -500]])
        self.assertEqual(image.height_um(calibration), [[-500, -501]])
        self.assertEqual(image.height_um(None), [[-500, -500]])
        round_trip = FocusCalibration.from_dict(json.loads(json.dumps(calibration.to_dict())))
        self.assertEqual(round_trip, calibration)

    def test_save_all(self):
        image = Image(ScanInfo(Status.COMPLETED, 2, 2, 4, 0, False), [0, 1], [0, 1],
                      [[1, 2], [3, 4]], [[-1, -2], [-3, -4]])
        with tempfile.TemporaryDirectory() as directory:
            paths = image.save_all(directory, metadata={'parameters': {'hz': 3}})
            self.assertEqual([p.name for p in paths],
                             ['scan.csv', 'scan.npz', 'signal.png', 'height.png', 'metadata.json'])
            record = json.loads(paths[-1].read_text())
            self.assertEqual(record['info']['status'], 'COMPLETED')
            self.assertEqual(record['parameters'], {'hz': 3})
            import numpy as np
            with np.load(paths[1]) as data:
                np.testing.assert_array_equal(data['height_um'], [[-1, -2], [-3, -4]])


class CliTests(unittest.TestCase):
    def test_scan_positional_form_and_options(self):
        scope, serial = client('OK SCAN\nDONE SCAN 3 51 51 0 0 0\n')
        run_cli(scope, 'scan 500 10 500 10 3 50 --origin TOP_LEFT --no-return')
        self.assertEqual(serial.writes, [b'SCAN SX=500 SX_STEP=10 T=500 T_STEP=10 HZ=3 SPEED=50 '
                                         b'ORIGIN=TOP_LEFT RETURN=0\n'])

    def test_scan_prints_timing_failure(self):
        scope, serial = client('OK SCAN\nDONE SCAN 7 1 1 0 0 0\nTIMING adc_read 35 48 1 1\n')
        output = run_cli(scope, 'scan 0 10 0 10 1 50')
        self.assertIn("stage='adc_read'", output)
        self.assertEqual(serial.writes[-1], b'TIMING\n')

    def test_scan_saves_csv_and_height(self):
        transcript = ('OK SCAN\nP 0 5 -1\nDONE SCAN 0 1 1 1 0 0\nBEGIN 0 1 1 1 0 0\n'
                      'SX 0 0\nT 0 0\nP 0 5 -1\nEND\n')
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(microscope, 'saved_calibration', return_value=None):
            csv_path = Path(directory) / 'scan.csv'
            height = Path(directory) / 'height.png'
            for flags, saved in [(f' --height-image {height}', True), (' --no-csv', False)]:
                scope, _ = client(transcript)
                run_cli(scope, f'scan 0 10 0 10 1 50 --output {csv_path}{flags}')
                self.assertEqual(csv_path.exists(), saved)
                csv_path.unlink(missing_ok=True)
            self.assertTrue(height.exists())

    def test_move_lock_and_servo_commands(self):
        scope, serial = client('OK MOVE_ABS\nDONE MOVE_ABS 0 SX=1 T=0 F=0\n'
                               'OK MOVE_REL\nDONE MOVE_REL 0 SX=1 T=0 F=-5\n'
                               'POS SX=1 T=0 F=-5\nOK LOCK\n'
                               'SERVO KP=1 KI=2 KD=0 SET=2048 LOST=0 SIGN=-1 STATE=LOCKED RATE=5000\n')
        run_cli(scope, 'move-abs --sx 1 --speed 100')
        run_cli(scope, 'move-rel --f -5')
        self.assertIn('focus_um=-5', run_cli(scope, 'pos'))
        run_cli(scope, 'lock')
        self.assertIn("state='LOCKED'", run_cli(scope, 'servo --kp 1 --sign -1'))
        self.assertEqual(serial.writes, [b'MOVE_ABS SX=1 SPEED=100\n', b'MOVE_REL F=-5\n', b'POS\n',
                                         b'LOCK 1\n', b'SERVO KP=1 SIGN=-1\n'])

    def test_focus_sweep_command(self):
        records = ''.join(f'W {i} {1900 + i} {-1000 * (1900 + i) / 4095:.6f} {s_curve(1900 + i)}\n'
                          for i in range(201))
        scope, serial = client('OK FSWEEP\n' + records + 'DONE FSWEEP 0 201 201\n')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'sweep.png'
            output = run_cli(scope, f'focus-sweep --start -463.98 --end -512.82 --output {path}')
            self.assertTrue(path.read_bytes().startswith(b'\x89PNG\r\n\x1a\n'))
        self.assertIn('COMPLETED: 201 points', output)
        self.assertIn('FocusCalibration(setpoint=', output)

    def test_command_defaults(self):
        args = microscope._parser(interactive=True).parse_args(['focus-sweep', '--show'])
        self.assertEqual((args.start, args.end, args.speed), (0, -1000, 100))
        self.assertTrue(args.show)


class InteractiveTests(unittest.TestCase):
    def test_interactive_reuses_connection(self):
        transport = SerialFake('READY 3\nPONG 3\nOK MOVE_ABS\nDONE MOVE_ABS 0 SX=0 T=0 F=-25\n'
                               'OK ADC\nDONE ADC 0 123 123\n')
        scope = Microscope(transport=transport)
        with patch.object(microscope, 'Microscope', return_value=scope) as factory, \
                patch('builtins.input', side_effect=['', 'help scan', 'move-abs --f invalid',
                                                     'PING', 'move-abs --f -25', 'adc', 'quit']), \
                patch('sys.stdout', new_callable=io.StringIO), \
                patch('sys.stderr', new_callable=io.StringIO):
            microscope.interactive('COM3')
        factory.assert_called_once_with('COM3', timeout=microscope.settings.TIMEOUT_S)
        self.assertEqual(transport.writes, [b'PING\n', b'MOVE_ABS F=-25\n', b'ADC\n'])
        self.assertTrue(transport.closed)

    def test_port_only_and_one_shot_cli(self):
        self.assertIsNone(microscope._parser().parse_args(['COM3']).command)
        args = microscope._parser().parse_args(['COM3', 'move-rel', '--sx', '-10', '--speed', '100'])
        self.assertEqual((args.port, args.command, args.sx), ('COM3', 'move-rel', -10))

    def test_interrupt_or_timeout_stops_and_closes(self):
        for error in (KeyboardInterrupt, TimeoutError('No reply')):
            transport = SerialFake('')
            scope = Microscope(transport=transport)
            with patch.object(microscope, 'Microscope', return_value=scope), \
                    patch('builtins.input', side_effect=['move-rel --sx 1 --speed 100', 'adc']), \
                    patch.object(scope, '_line', side_effect=error), \
                    patch('sys.stdout', new_callable=io.StringIO):
                microscope.interactive('COM3')
            # STOP is sent and the session ends before the next command.
            self.assertEqual(transport.writes, [b'MOVE_REL SX=1 SPEED=100\n', b'STOP\n'])
            self.assertTrue(transport.closed)

    def test_disconnect_ends_session_without_stop(self):
        transport = SerialFake('')
        scope = Microscope(transport=transport)
        with patch.object(microscope, 'Microscope', return_value=scope), \
                patch('builtins.input', side_effect=['adc', 'ping']), \
                patch.object(scope, '_line', side_effect=DisconnectedError('gone')), \
                patch('sys.stdout', new_callable=io.StringIO) as output:
            microscope.interactive('COM3')
        self.assertEqual(transport.writes, [b'ADC\n'])
        self.assertTrue(transport.closed)
        self.assertIn('gone', output.getvalue())

    def test_port_that_cannot_be_opened_is_reported(self):
        with patch.object(microscope, 'Microscope', side_effect=DisconnectedError('in use')), \
                patch('builtins.input') as prompt, \
                patch('sys.stdout', new_callable=io.StringIO) as output:
            microscope.interactive('COM3')
        prompt.assert_not_called()
        self.assertIn('in use', output.getvalue())


class ImageTests(unittest.TestCase):
    def test_grayscale_coordinates_and_partial_samples(self):
        import numpy as np
        from matplotlib.figure import Figure

        image = Image(ScanInfo(Status.CANCELLED, 2, 3, 5, 0, False),
                      [2, -2], [-3, 0, 4], [[1, 2, 3], [4, 5, math.nan]])
        savefig = Figure.savefig

        def inspect_and_save(figure, path, **kwargs):
            axes = figure.axes[0]
            mesh = axes.collections[0]
            values = mesh.get_array().reshape(3, 2)
            np.testing.assert_array_equal(values[:, 0], [1, 2, 3])
            self.assertTrue(values.mask[2, 1])
            np.testing.assert_allclose(mesh.get_coordinates()[0, :, 0], [4, 0, -4])
            np.testing.assert_allclose(mesh.get_coordinates()[:, 0, 1], [-4.5, -1.5, 2, 6])
            self.assertEqual(axes.get_xlabel(), 'Stage X (µm)')
            self.assertEqual(axes.get_ylabel(), 'Tracking (µm)')
            self.assertEqual(mesh.cmap(0.0), (0, 0, 0, 1))
            self.assertEqual(mesh.cmap(1.0), (1, 1, 1, 1))
            self.assertEqual(mesh.cmap.get_bad()[3], 0)
            self.assertEqual(axes.patch.get_hatch(), '///')
            return savefig(figure, path, **kwargs)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'scan.png'
            with patch.object(Figure, 'savefig', inspect_and_save):
                image.save_image(path)
            self.assertTrue(path.read_bytes().startswith(b'\x89PNG\r\n\x1a\n'))

    def test_single_sample_image_and_channels(self):
        image = Image(ScanInfo(Status.COMPLETED, 1, 1, 1, 0, False), [0], [0], [[10]], [[-3]])
        with tempfile.TemporaryDirectory() as directory:
            for channel in microscope.IMAGE_CHANNELS:
                path = Path(directory) / f'{channel}.png'
                image.save_image(path, channel=channel)
                self.assertGreater(path.stat().st_size, 0)
        with self.assertRaises(ValueError):
            image.channel('colour')


class LocalSettingsTests(unittest.TestCase):
    def test_save_merges_and_overrides_load(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(microscope.settings, 'LOCAL_DIR', Path(directory)), \
                patch.object(microscope.settings, 'LOCAL_SETTINGS', Path(directory) / 'settings.json'):
            self.assertEqual(microscope.settings.local_settings(), {})
            self.assertIsNone(microscope.saved_calibration())
            microscope.settings.save_local_settings({'SERIAL_PORT': '/dev/x'})
            calibration = FocusCalibration(2048, 40, -10, -500, 200, 10)
            microscope.settings.save_local_settings({'focus_calibration': calibration.to_dict()})
            self.assertEqual(microscope.settings.local_settings()['SERIAL_PORT'], '/dev/x')
            self.assertEqual(microscope.saved_calibration(), calibration)


if __name__ == '__main__':
    unittest.main()
