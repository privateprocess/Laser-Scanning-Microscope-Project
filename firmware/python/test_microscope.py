import csv
import io
import math
from pathlib import Path
import tempfile
import unittest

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
            'OK MOVE\nDONE MOVE 0 2.5 10 20\nOK ADC\nDONE ADC 0 123 nan\n')
        self.assertEqual(scope.ping(), 1)
        self.assertEqual(scope.move_x(-1.25, 100), (Status.COMPLETED, -1.25))
        self.assertEqual(scope.set_y(50)[0], Status.COMPLETED)
        self.assertEqual(scope.set_z(-100)[0], Status.COMPLETED)
        self.assertEqual(scope.move(2.5, 10, 20, 100), (Status.COMPLETED, 2.5, 10, 20))
        status, raw, measured = scope.read_adc()
        self.assertEqual((status, raw), (Status.COMPLETED, 123))
        self.assertTrue(math.isnan(measured))
        self.assertEqual(serial.writes, [b'PING\n', b'X -1.25 100\n', b'Y 50\n',
                         b'Z -100\n', b'MOVE 2.5 10 20 100\n', b'ADC\n'])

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

    def test_bad_sample_count(self):
        scope, _ = self.client('BEGIN 8 1 1 1 0 0\nX 0 0\nY 0 0\nZ 0 nan\nEND\n')
        with self.assertRaises(ProtocolError): scope.fetch()


if __name__ == '__main__':
    unittest.main()
