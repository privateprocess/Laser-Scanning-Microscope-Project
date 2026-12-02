"""Tests of the Python client against scripted firmware replies (no hardware)."""
import csv
import io
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import microscope
from microscope import (DisconnectedError, Image, Microscope, Position, ProtocolError, ScanInfo,
                        Status)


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


class ProtocolTests(unittest.TestCase):
    def client(self, transcript):
        transport = SerialFake(transcript)
        return Microscope(transport=transport, timeout=1), transport

    def test_moves_and_position(self):
        scope, serial = self.client(
            'READY 2\nPONG 2\nPOS SX=0 T=nan F=nan\n'
            'OK MOVE_ABS\nDONE MOVE_ABS 0 SX=10 T=-100.0244 F=-200\n'
            'OK MOVE_REL\nDONE MOVE_REL 0 SX=8.75 T=-100.0244 F=-200\n'
            'OK MOVE_REL\nDONE MOVE_REL 11 SX=8.75 T=nan F=nan\n'
            'OK ADC\nDONE ADC 0 123 nan\n')
        self.assertEqual(scope.ping(), 2)
        position = scope.position()
        self.assertEqual(position.stage_x_um, 0)
        self.assertTrue(math.isnan(position.tracking_um))
        self.assertEqual(scope.move_abs(sx=10, t=-100, f=-200, speed=100),
                         (Status.COMPLETED, Position(10, -100.0244, -200)))
        self.assertEqual(scope.move_rel(sx=-1.25, speed=100)[1].stage_x_um, 8.75)
        self.assertEqual(scope.move_rel(t=5)[0], Status.POSITION_UNKNOWN)
        status, raw, signal = scope.read_adc()
        self.assertEqual((status, raw), (Status.COMPLETED, 123))
        self.assertTrue(math.isnan(signal))
        self.assertEqual(serial.writes, [
            b'PING\n', b'POS\n', b'MOVE_ABS SX=10 T=-100 F=-200 SPEED=100\n',
            b'MOVE_REL SX=-1.25 SPEED=100\n', b'MOVE_REL T=5\n', b'ADC\n'])

    def test_move_arguments_checked_before_sending(self):
        scope, serial = self.client('')
        for kwargs in ({}, {'sx': 1}, {'t': 1, 'speed': 100}, {'f': math.nan}):
            with self.assertRaises(ValueError):
                scope.move_abs(**kwargs)
        self.assertEqual(serial.writes, [])

    def test_old_firmware_is_reported(self):
        scope, _ = self.client('PONG 1\n')
        with self.assertRaisesRegex(ProtocolError, 'reflash'):
            scope.ping()

    def test_scan_reconstruction_non_square(self):
        transcript = ('OK SCAN\nDONE SCAN 0 2 3 6 0 0\nBEGIN 0 2 3 6 0 0\n'
                      'SX 0 -1\nSX 1 1\nT 0 -10\nT 1 0\nT 2 10\n'
                      'S 0 1\nS 1 2\nS 2 3\nS 3 4\nS 4 5\nS 5 6\nEND\n')
        scope, serial = self.client(transcript)
        scope.start_scan(sx_extent_um=2, sx_step_um=2, t_extent_um=20, t_step_um=10,
                         sweep_hz=5, speed_um_s=100)
        info = scope.wait_scan()
        image = scope.fetch()
        self.assertEqual(image.info, info)
        self.assertEqual(image.stage_x_um, [-1, 1])
        self.assertEqual(image.tracking_um, [-10, 0, 10])
        self.assertEqual(image.signal, [[1, 2, 3], [4, 5, 6]])
        self.assertEqual(serial.writes[0],
                         b'SCAN SX=2 SX_STEP=2 T=20 T_STEP=10 HZ=5 SPEED=100 ORIGIN=CENTER RETURN=1\n')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'image.csv'
            image.save_csv(path)
            rows = list(csv.reader(io.StringIO(path.read_text())))
            self.assertEqual(rows[0], ['stage_x_um', 'tracking_um', 'signal'])
            self.assertEqual(list(map(float, rows[-1])), [1, 10, 6])

    def test_stop_preserves_partial_image(self):
        scope, serial = self.client('OK STOP\nDONE SCAN 8 1 2 1 0.3125 0\n'
                                    'BEGIN 8 1 2 1 0.3125 0\nSX 0 0\nT 0 0\nT 1 1\nS 0 9\nS 1 nan\nEND\n')
        scope.stop()
        self.assertEqual(scope.wait_scan().status, Status.CANCELLED)
        image = scope.fetch()
        self.assertTrue(math.isnan(image.signal[0][1]))
        self.assertEqual(serial.writes[0], b'STOP\n')

    def test_busy_no_retry(self):
        scope, serial = self.client('ERR BUSY\n')
        with self.assertRaises(ProtocolError):
            scope.move_rel(sx=1, speed=100)
        self.assertEqual(serial.writes, [b'MOVE_REL SX=1 SPEED=100\n'])

    def test_blank_lines_during_scan_and_fetch(self):
        transcript = ('READY 2\nOK SCAN\nDONE SCAN 0 1 1 1 0 0\n'
                      'BEGIN 0 1 1 1 0 0\nSX 0 0\nT 0 0\nS 0 123\nEND\n')
        # Fragmented CRLF and blank/whitespace-only lines around replies.
        transcript = '\r\n \t\r\n' + transcript.replace('\n', '\r\n\n \t\r\n')
        scope, serial = self.client(transcript)
        scope.start_scan(sx_extent_um=0, sx_step_um=10, t_extent_um=0, t_step_um=10,
                         sweep_hz=1, speed_um_s=50)
        info = scope.wait_scan()
        image = scope.fetch()
        self.assertEqual(info, image.info)
        self.assertEqual(image.signal, [[123]])
        self.assertEqual(len(serial.writes), 2)

    def test_blank_lines_do_not_hide_errors_or_extend_timeout(self):
        for reply in ['ERR BUSY\n', 'DONE ADC 0 0 0\n']:
            scope, serial = self.client('\n\r\n' + reply)
            with self.assertRaises(ProtocolError):
                scope.ping()
            self.assertEqual(serial.writes, [b'PING\n'])
        scope, serial = self.client('\n \t\r\n' * 10)
        scope.timeout = 0.005
        with self.assertRaises(TimeoutError):
            scope.ping()
        self.assertEqual(serial.writes, [b'PING\n'])

    def test_reject_injection_before_writing(self):
        scope, serial = self.client('')
        for command in ['ADC\nMOVE_REL T=1', 'a' * 256]:
            with self.assertRaises(ValueError):
                scope.send(command)
        self.assertEqual(serial.writes, [])

    def test_reject_missing_point(self):
        scope, _ = self.client('BEGIN 0 1 1 1 0 0\nSX 0 0\nT 0 0\nS 1 9\nEND\n')
        with self.assertRaises(ProtocolError):
            scope.fetch()

    def test_bad_sample_count(self):
        scope, _ = self.client('BEGIN 8 1 1 1 0 0\nSX 0 0\nT 0 0\nS 0 nan\nEND\n')
        with self.assertRaises(ProtocolError):
            scope.fetch()

    def test_timeout_does_not_retry(self):
        scope, serial = self.client('OK MOVE_REL\nDONE MOVE_REL')
        scope.timeout = 0.005
        with self.assertRaises(TimeoutError):
            scope.move_rel(sx=1, speed=100)
        self.assertEqual(len(serial.writes), 1)

    def test_immediate_replies_use_the_short_timeout(self):
        scope, _ = self.client('')
        scope.timeout, scope.reply_timeout = 100, 0.01
        start = time.monotonic()
        for command in (scope.ping, scope.status, scope.position, scope.read_adc):
            with self.assertRaises(TimeoutError):
                command()
        self.assertLess(time.monotonic() - start, 5)

    def test_serial_errors_are_disconnects(self):
        for method in ('read', 'write'):
            scope, serial = self.client('PONG 2\n')
            with patch.object(serial, method, side_effect=OSError(5, 'Input/output error')):
                with self.assertRaises(DisconnectedError):
                    scope.ping()

    def test_malformed_replies_are_protocol_errors(self):
        for reply in ['OK MOVE_ABS\nDONE MOVE_ABS zero SX=0 T=0 F=0\n',
                      'OK MOVE_ABS\nDONE MOVE_ABS 0 SX=x T=0 F=0\n',
                      'OK MOVE_ABS\nDONE MOVE_ABS 99 SX=0 T=0 F=0\n',
                      'OK MOVE_ABS\nDONE MOVE_ABS 0 T=0 SX=0 F=0\n',
                      'OK MOVE_ABS\nDONE MOVE_ABS 0\n']:
            scope, _ = self.client(reply)
            with self.assertRaises(ProtocolError):
                scope.move_abs(t=0)
        scope, _ = self.client('OK ADC\nDONE ADC 0 x nan\n')
        with self.assertRaises(ProtocolError):
            scope.read_adc()
        scope, _ = self.client('BEGIN 0 1 1 1 0 0\nSX zero 0\n')
        with self.assertRaises(ProtocolError):
            scope.fetch()

    def test_scan_averaging_commands(self):
        parameters = dict(sx_extent_um=500, sx_step_um=10, t_extent_um=500,
                          t_step_um=10, sweep_hz=3, speed_um_s=50)
        base = 'SCAN SX=500 SX_STEP=10 T=500 T_STEP=10 HZ=3 SPEED=50 ORIGIN=CENTER RETURN=1'
        for count in [1, 2, 3, -1, 2147483647]:
            scope, serial = self.client('OK SCAN\n')
            scope.start_scan(**parameters, samples_per_point=count)
            suffix = '' if count == 1 else f' SAMPLES={count}'
            self.assertEqual(serial.writes, [f'{base}{suffix}\n'.encode()])
        scope, serial = self.client('')
        for count in [0, -2, 1.5, True, '3', 2147483648, math.nan, math.inf]:
            with self.assertRaises(ValueError):
                scope.start_scan(**parameters, samples_per_point=count)
        with self.assertRaises(ValueError):
            scope.start_scan(**parameters, origin='MIDDLE')
        self.assertEqual(serial.writes, [])

    def test_timing_rejects_malformed_reply(self):
        for response in ['TIMING bad 1 2 3 4', 'TIMING adc_read -1 2 3 1',
                         'TIMING adc_read 35 40 3 4', 'TIMING adc_read x 40 3 1']:
            scope, _ = self.client(response + '\n')
            with self.assertRaises(ProtocolError):
                scope.scan_timing()


class CliTests(unittest.TestCase):
    def client(self, transcript):
        transport = SerialFake(transcript)
        return Microscope(transport=transport, timeout=1), transport

    def test_scan_keeps_positional_form_and_forwards_options(self):
        scope, serial = self.client('OK SCAN\nDONE SCAN 3 51 51 0 0 0\n')
        run_cli(scope, 'scan 500 10 500 10 3 50 --samples-per-point -1 --origin TOP_LEFT --no-return')
        self.assertEqual(serial.writes, [b'SCAN SX=500 SX_STEP=10 T=500 T_STEP=10 HZ=3 SPEED=50 '
                                         b'ORIGIN=TOP_LEFT RETURN=0 SAMPLES=-1\n'])

    def test_scan_prints_timing_failure(self):
        scope, serial = self.client('OK SCAN\nDONE SCAN 7 1 1 0 0 0\nTIMING adc_read 35 48 1 1\n')
        output = run_cli(scope, 'scan 0 10 0 10 1 50')
        self.assertIn("stage='adc_read'", output)
        self.assertIn('elapsed_us=48', output)
        self.assertEqual(serial.writes[-1], b'TIMING\n')

    def test_scan_no_csv(self):
        transcript = 'OK SCAN\nDONE SCAN 0 1 1 1 0 0\nBEGIN 0 1 1 1 0 0\nSX 0 0\nT 0 0\nS 0 5\nEND\n'
        with tempfile.TemporaryDirectory() as directory:
            csv_path = Path(directory) / 'scan.csv'
            for flags, saved in [('', True), (' --no-csv', False)]:
                scope, _ = self.client(transcript)
                run_cli(scope, f'scan 0 10 0 10 1 50 --output {csv_path}{flags}')
                self.assertEqual(csv_path.exists(), saved)
                csv_path.unlink(missing_ok=True)

    def test_move_commands(self):
        scope, serial = self.client('OK MOVE_ABS\nDONE MOVE_ABS 0 SX=1 T=nan F=nan\n'
                                    'OK MOVE_REL\nDONE MOVE_REL 0 SX=1 T=nan F=-5\n'
                                    'POS SX=1 T=nan F=-5\n')
        run_cli(scope, 'move-abs --sx 1 --speed 100')
        run_cli(scope, 'move-rel --f -5')
        self.assertIn('focus_um=-5', run_cli(scope, 'pos'))
        self.assertEqual(serial.writes, [b'MOVE_ABS SX=1 SPEED=100\n', b'MOVE_REL F=-5\n', b'POS\n'])


class FocusSweepTests(unittest.TestCase):
    def test_sweep_order_settling_and_quantized_distance(self):
        transcript = 'POS SX=0 T=nan F=-350.25\n'
        transcript += ''.join(f'OK MOVE_ABS\nDONE MOVE_ABS 0 SX=0 T=nan F={position}\n'
                              f'OK ADC\nDONE ADC 0 {raw} nan\n'
                              for position, raw in [(0, 2000), (-499.878, 2100), (-1000, 2200),
                                                    (-1000, 2210), (-499.878, 2110), (0, 2010)])
        transcript += 'OK MOVE_ABS\nDONE MOVE_ABS 0 SX=0 T=nan F=-350.25\n'
        transport = SerialFake(transcript)
        scope = Microscope(transport=transport)
        events = []
        write = transport.write

        def record_write(data):
            events.append(data)
            return write(data)

        with patch.object(transport, 'write', side_effect=record_write), \
                patch('microscope.time.sleep', side_effect=lambda delay: events.append(delay)):
            result = scope.sweep_focus(points=3, settle_s=0.2)
        expected = [b'POS\n']
        for f in [0, -500, -1000, -1000, -500, 0]:
            expected.extend([f'MOVE_ABS F={f}\n'.encode(), 0.2, b'ADC\n'])
        expected.append(b'MOVE_ABS F=-350.25\n')  # back to where focus was before
        self.assertEqual(events, expected)
        self.assertEqual(result.outward, [(0, 2000), (-499.878, 2100), (-1000, 2200)])
        self.assertEqual(result.returning[-1], (0, 2010))
        self.assertEqual(result.final_focus_um, -350.25)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'sweep.png'
            result.save_plot(path)
            self.assertTrue(path.read_bytes().startswith(b'\x89PNG\r\n\x1a\n'))

    def test_unset_focus_stays_at_start(self):
        transcript = 'POS SX=0 T=nan F=nan\n' + ''.join(
            f'OK MOVE_ABS\nDONE MOVE_ABS 0 SX=0 T=nan F={f}\nOK ADC\nDONE ADC 0 1 nan\n'
            for f in [0, -1000, -1000, 0])
        transport = SerialFake(transcript)
        with patch('microscope.time.sleep'):
            result = Microscope(transport=transport).sweep_focus(points=2)
        self.assertEqual(transport.writes[-1], b'ADC\n')  # no return move
        self.assertEqual(result.final_focus_um, 0)

    def test_failure_does_not_continue_or_return(self):
        for transcript, expected in [
            ('OK MOVE_ABS\nDONE MOVE_ABS 3 SX=0 T=nan F=nan\n', [b'MOVE_ABS F=0\n']),
            ('OK MOVE_ABS\nDONE MOVE_ABS 0 SX=0 T=nan F=0\nOK ADC\nDONE ADC 8 0 nan\n',
             [b'MOVE_ABS F=0\n', b'ADC\n']),
        ]:
            transport = SerialFake('POS SX=0 T=nan F=-350\n' + transcript)
            expected = [b'POS\n'] + expected
            with patch('microscope.time.sleep'), self.assertRaises(ProtocolError):
                Microscope(transport=transport).sweep_focus(points=3)
            self.assertEqual(transport.writes, expected)

    def test_invalid_parameters_do_not_move(self):
        transport = SerialFake('')
        scope = Microscope(transport=transport)
        for kwargs in ({'points': 1}, {'settle_s': 0}, {'end_um': 0},
                       {'end_um': math.nan}, {'settle_s': math.inf}):
            with self.assertRaises(ValueError):
                scope.sweep_focus(**kwargs)
        self.assertEqual(transport.writes, [])

    def test_command_defaults(self):
        args = microscope._parser(interactive=True).parse_args(['focus-sweep', '--show'])
        self.assertEqual((args.start, args.end, args.points, args.settle), (0, -1000, 101, 0.1))
        self.assertTrue(args.show)


class InteractiveTests(unittest.TestCase):
    def test_interactive_reuses_connection(self):
        transport = SerialFake('READY 2\nPONG 2\nOK MOVE_ABS\nDONE MOVE_ABS 0 SX=0 T=nan F=-25\n'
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

    def test_single_sample_image(self):
        image = Image(ScanInfo(Status.COMPLETED, 1, 1, 1, 0, False), [0], [0], [[10]])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'single.png'
            image.save_image(path)
            self.assertGreater(path.stat().st_size, 0)


if __name__ == '__main__':
    unittest.main()
