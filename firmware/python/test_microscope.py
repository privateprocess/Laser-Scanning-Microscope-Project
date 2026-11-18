import csv
import io
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import microscope
from microscope import Microscope, ProtocolError, Status, Image, ScanInfo


class SerialFake:
    """Fragmented stream, including timeout reads in the middle of a line."""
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


class ProtocolTests(unittest.TestCase):
    def client(self, transcript):
        transport = SerialFake(transcript)
        return Microscope(transport=transport, timeout=1), transport

    def test_manual_units(self):
        scope, serial = self.client('READY 1\nPONG 1\nOK X\nDONE X 0 -1.25\n'
            'OK Y\nDONE Y 0 50.06105\nOK Z\nDONE Z 0 -99.999\n'
            'OK MOVE\nDONE MOVE 0 2.5 10 -20\nOK ADC\nDONE ADC 0 123 nan\n')
        self.assertEqual(scope.ping(), 1)
        self.assertEqual(scope.move_x(-1.25, 100), (Status.COMPLETED, -1.25))
        self.assertEqual(scope.set_y(50)[0], Status.COMPLETED)
        self.assertEqual(scope.set_z(-100)[0], Status.COMPLETED)
        self.assertEqual(scope.move(2.5, 10, -20, 100), (Status.COMPLETED, 2.5, 10, -20))
        status, raw, measured = scope.read_adc()
        self.assertEqual((status, raw), (Status.COMPLETED, 123))
        self.assertTrue(math.isnan(measured))
        self.assertEqual(serial.writes, [b'PING\n', b'X -1.25 100\n', b'Y 50\n',
                         b'Z -100\n', b'MOVE 2.5 10 -20 100\n', b'ADC\n'])

    def test_scan_reconstruction_non_square(self):
        transcript = ('OK SCAN\nDONE SCAN 0 2 3 6 0 0\nBEGIN 0 2 3 6 0 0\n'
                      'X 0 -1\nX 1 1\nY 0 -10\nY 1 0\nY 2 10\n'
                      'Z 0 1\nZ 1 2\nZ 2 3\nZ 3 4\nZ 4 5\nZ 5 6\nEND\n')
        scope, serial = self.client(transcript)
        scope.start_scan(x_extent_um=2, x_resolution_um=2, y_extent_um=20,
                         y_resolution_um=10, sweep_hz=5, slow_speed_um_s=100)
        info = scope.wait_scan()
        image = scope.fetch()
        self.assertEqual(image.info, info)
        self.assertEqual(image.x_um, [-1, 1])
        self.assertEqual(image.y_um, [-10, 0, 10])
        self.assertEqual(image.z_um, [[1, 2, 3], [4, 5, 6]])
        self.assertEqual(serial.writes[0], b'SCAN 2 2 20 10 5 100 CENTER 1\n')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'image.csv'
            image.save_csv(path)
            rows = list(csv.reader(io.StringIO(path.read_text())))
            self.assertEqual(rows[0], ['x_um', 'y_um', 'z_um'])
            self.assertEqual(list(map(float, rows[-1])), [1, 10, 6])

    def test_stop_preserves_partial_image(self):
        scope, serial = self.client('OK STOP\nDONE SCAN 8 1 2 1 0.3125 0\n'
            'BEGIN 8 1 2 1 0.3125 0\nX 0 0\nY 0 0\nY 1 1\nZ 0 9\nZ 1 nan\nEND\n')
        scope.stop()
        self.assertEqual(scope.wait_scan().status, Status.CANCELLED)
        image = scope.fetch()
        self.assertTrue(math.isnan(image.z_um[0][1]))
        self.assertEqual(serial.writes[0], b'STOP\n')

    def test_busy_no_retry(self):
        scope, serial = self.client('ERR BUSY\n')
        with self.assertRaises(ProtocolError):
            scope.move_x(1, 100)
        self.assertEqual(serial.writes, [b'X 1 100\n'])

    def test_blank_lines_during_scan_and_fetch(self):
        transcript = ('READY 1\nOK SCAN\nDONE SCAN 0 1 1 1 0 0\n'
                      'BEGIN 0 1 1 1 0 0\nX 0 0\nY 0 0\nZ 0 123\nEND\n')
        # Includes fragmented CRLF and blank/whitespace-only lines around replies.
        transcript = '\r\n \t\r\n' + transcript.replace('\n', '\r\n\n \t\r\n')
        scope, serial = self.client(transcript)
        scope.start_scan(x_extent_um=0, x_resolution_um=10, y_extent_um=0,
                         y_resolution_um=10, sweep_hz=1, slow_speed_um_s=50)
        info = scope.wait_scan()
        image = scope.fetch()
        self.assertEqual(info, image.info)
        self.assertEqual(image.z_um, [[123]])
        self.assertEqual(serial.writes, [b'SCAN 0 10 0 10 1 50 CENTER 1\n', b'FETCH\n'])

    def test_blank_lines_do_not_hide_errors_or_extend_timeout(self):
        for reply in ['ERR BUSY\n', 'DONE Z 0 0\n']:
            scope, serial = self.client('\n\r\n' + reply)
            with self.assertRaises(ProtocolError):
                scope.ping()
            self.assertEqual(serial.writes, [b'PING\n'])
        scope, serial = self.client('\n \t\r\n' * 10)
        scope.timeout = 0.005
        with self.assertRaises(TimeoutError):
            scope.ping()
        self.assertEqual(serial.writes, [b'PING\n'])

    def test_reject_injection_and_nan_before_writing(self):
        scope, serial = self.client('')
        for command in ['X 1 100\nZ 1', 'a' * 256]:
            with self.assertRaises(ValueError): scope.send(command)
        with self.assertRaises(ValueError): scope.set_z(float('nan'))
        self.assertEqual(serial.writes, [])

    def test_reject_missing_point(self):
        scope, _ = self.client('BEGIN 0 1 1 1 0 0\nX 0 0\nY 0 0\nZ 1 9\nEND\n')
        with self.assertRaises(ProtocolError): scope.fetch()

    def test_timeout_does_not_retry(self):
        scope, serial = self.client('OK X\nDONE X')
        scope.timeout = 0.005
        with self.assertRaises(TimeoutError): scope.move_x(1, 100)
        self.assertEqual(serial.writes, [b'X 1 100\n'])

    def test_malformed_numbers_are_protocol_errors(self):
        for reply in ['OK X\nDONE X zero 1\n', 'OK X\nDONE X 0 one\n', 'OK X\nDONE X 99 1\n']:
            scope, _ = self.client(reply)
            with self.assertRaises(ProtocolError):
                scope.move_x(1, 100)
        scope, _ = self.client('OK ADC\nDONE ADC 0 x nan\n')
        with self.assertRaises(ProtocolError):
            scope.read_adc()
        scope, _ = self.client('BEGIN 0 1 1 1 0 0\nX zero 0\n')
        with self.assertRaises(ProtocolError):
            scope.fetch()

    def test_scan_no_csv(self):
        transcript = 'OK SCAN\nDONE SCAN 0 1 1 1 0 0\nBEGIN 0 1 1 1 0 0\nX 0 0\nY 0 0\nZ 0 5\nEND\n'
        with tempfile.TemporaryDirectory() as directory:
            csv_path = Path(directory) / 'scan.csv'
            for flags, saved in [([], True), (['--no-csv'], False)]:
                args = microscope._parser(interactive=True).parse_args(
                    ['scan', '0', '10', '0', '10', '1', '50', '--output', str(csv_path)] + flags)
                csv_path.unlink(missing_ok=True)
                scope, _ = self.client(transcript)
                with patch('sys.stdout', new_callable=io.StringIO):
                    microscope._execute(scope, args)
                self.assertEqual(csv_path.exists(), saved)

    def test_bad_sample_count(self):
        scope, _ = self.client('BEGIN 8 1 1 1 0 0\nX 0 0\nY 0 0\nZ 0 nan\nEND\n')
        with self.assertRaises(ProtocolError): scope.fetch()

    def test_scan_averaging_commands(self):
        parameters = dict(x_extent_um=500, x_resolution_um=10, y_extent_um=500,
                          y_resolution_um=10, sweep_hz=3, slow_speed_um_s=50)
        for count in [1, 2, 3, -1, 2147483647]:
            scope, serial = self.client('OK SCAN\n')
            scope.start_scan(**parameters, samples_per_point=count)
            suffix = '' if count == 1 else f' {count}'
            self.assertEqual(serial.writes, [f'SCAN 500 10 500 10 3 50 CENTER 1{suffix}\n'.encode()])
        scope, serial = self.client('')
        for count in [0, -2, 1.5, True, '3', 2147483648, math.nan, math.inf]:
            with self.assertRaises(ValueError):
                scope.start_scan(**parameters, samples_per_point=count)
        self.assertEqual(serial.writes, [])

    def test_cli_forwards_scan_averaging(self):
        args = microscope._parser(interactive=True).parse_args(
            'scan 500 10 500 10 3 50 --samples-per-point -1'.split())
        # A rejected scan has no image to fetch, but must carry the selected
        # averaging mode all the way from the prompt to the firmware.
        scope, serial = self.client('OK SCAN\nDONE SCAN 3 51 51 0 0 0\n')
        with patch('sys.stdout', new_callable=io.StringIO):
            microscope._execute(scope, args)
        self.assertEqual(serial.writes, [b'SCAN 500 10 500 10 3 50 CENTER 1 -1\n'])

    def test_scan_prints_timing_failure(self):
        args = microscope._parser(interactive=True).parse_args('scan 0 10 0 10 1 50'.split())
        scope, serial = self.client('OK SCAN\nDONE SCAN 7 1 1 0 0 0\nTIMING adc_read 35 48 1 1\n')
        with patch('sys.stdout', new_callable=io.StringIO) as output:
            microscope._execute(scope, args)
        self.assertIn("stage='adc_read'", output.getvalue())
        self.assertIn('elapsed_us=48', output.getvalue())
        self.assertEqual(serial.writes, [b'SCAN 0 10 0 10 1 50 CENTER 1\n', b'TIMING\n'])

    def test_timing_rejects_malformed_reply(self):
        for response in ['TIMING bad 1 2 3 4', 'TIMING adc_read -1 2 3 1',
                         'TIMING adc_read 35 40 3 4', 'TIMING adc_read x 40 3 1']:
            scope, _ = self.client(response + '\n')
            with self.assertRaises(ProtocolError):
                scope.scan_timing()


class ZSweepTests(unittest.TestCase):
    def test_sweep_order_settling_and_quantized_distance(self):
        transcript = ''.join(f'OK Z\nDONE Z 0 {position}\nOK ADC\nDONE ADC 0 {raw} nan\n'
                             for position, raw in [(0, 2000), (-499.878, 2100), (-1000, 2200),
                                                   (-1000, 2210), (-499.878, 2110), (0, 2010)])
        transport = SerialFake(transcript)
        scope = Microscope(transport=transport)
        events = []
        write = transport.write

        def record_write(data):
            events.append(data)
            return write(data)

        with patch.object(transport, 'write', side_effect=record_write), \
                patch('microscope.time.sleep', side_effect=lambda delay: events.append(delay)):
            result = scope.sweep_z(points=3, settle_s=0.2)
        expected = []
        for z in [0, -500, -1000, -1000, -500, 0]:
            expected.extend([f'Z {z}\n'.encode(), 0.2, b'ADC\n'])
        self.assertEqual(events, expected)
        self.assertEqual(result.outward, [(0, 2000), (-499.878, 2100), (-1000, 2200)])
        self.assertEqual(result.returning[-1], (0, 2010))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'sweep.png'
            result.save_plot(path)
            self.assertTrue(path.read_bytes().startswith(b'\x89PNG\r\n\x1a\n'))

    def test_failure_does_not_continue_or_return(self):
        for transcript, expected in [
            ('OK Z\nDONE Z 3 nan\n', [b'Z 0\n']),
            ('OK Z\nDONE Z 0 0\nOK ADC\nDONE ADC 8 0 nan\n', [b'Z 0\n', b'ADC\n']),
        ]:
            transport = SerialFake(transcript)
            with patch('microscope.time.sleep'), self.assertRaises(ProtocolError):
                Microscope(transport=transport).sweep_z(points=3)
            self.assertEqual(transport.writes, expected)

    def test_invalid_parameters_do_not_move(self):
        transport = SerialFake('')
        scope = Microscope(transport=transport)
        for kwargs in ({'points': 1}, {'settle_s': 0}, {'end_um': 0},
                       {'end_um': math.nan}, {'settle_s': math.inf}):
            with self.assertRaises(ValueError):
                scope.sweep_z(**kwargs)
        self.assertEqual(transport.writes, [])

    def test_command_defaults(self):
        args = microscope._parser(interactive=True).parse_args(['z-sweep', '--show'])
        self.assertEqual((args.start, args.end, args.points, args.settle), (0, -1000, 101, 0.1))
        self.assertTrue(args.show)


class InteractiveTests(unittest.TestCase):
    def test_interactive_reuses_connection(self):
        transport = SerialFake('READY 1\nPONG 1\nOK Z\nDONE Z 0 -25\n'
                               'OK ADC\nDONE ADC 0 123 123\n')
        scope = Microscope(transport=transport)
        with patch.object(microscope, 'Microscope', return_value=scope) as factory, \
                patch('builtins.input', side_effect=['', 'help scan', 'z invalid',
                      'PING', 'z -25', 'adc', 'quit']), \
                patch('sys.stdout', new_callable=io.StringIO), \
                patch('sys.stderr', new_callable=io.StringIO):
            microscope.interactive('COM3')
        factory.assert_called_once_with('COM3', timeout=microscope.settings.TIMEOUT_S)
        self.assertEqual(transport.writes, [b'PING\n', b'Z -25\n', b'ADC\n'])
        self.assertTrue(transport.closed)

    def test_port_only_and_existing_cli(self):
        self.assertIsNone(microscope._parser().parse_args(['COM3']).command)
        args = microscope._parser().parse_args(['COM3', 'x', '-10', '100'])
        self.assertEqual((args.port, args.command, args.distance_um), ('COM3', 'x', -10))

    def test_interrupt_stops_and_closes(self):
        transport = SerialFake('')
        scope = Microscope(transport=transport)
        with patch.object(microscope, 'Microscope', return_value=scope), \
                patch('builtins.input', side_effect=['x 1 100']), \
                patch.object(scope, '_line', side_effect=KeyboardInterrupt), \
                patch('sys.stdout', new_callable=io.StringIO):
            microscope.interactive('COM3')
        self.assertEqual(transport.writes, [b'X 1 100\n', b'STOP\n'])
        self.assertTrue(transport.closed)

    def test_timeout_does_not_start_next_command(self):
        transport = SerialFake('')
        scope = Microscope(transport=transport)
        with patch.object(microscope, 'Microscope', return_value=scope), \
                patch('builtins.input', side_effect=['x 1 100', 'z -25']), \
                patch.object(scope, '_line', side_effect=TimeoutError('No reply')), \
                patch('sys.stdout', new_callable=io.StringIO):
            microscope.interactive('COM3')
        self.assertEqual(transport.writes, [b'X 1 100\n', b'STOP\n'])
        self.assertTrue(transport.closed)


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
            self.assertEqual(axes.get_xlabel(), 'X (µm)')
            self.assertEqual(axes.get_ylabel(), 'Y (µm)')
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
        image = Image(ScanInfo(Status.COMPLETED, 1, 1, 1, 0, False),
                      [0], [0], [[10]])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'single.png'
            image.save_image(path)
            self.assertGreater(path.stat().st_size, 0)


if __name__ == '__main__':
    unittest.main()
