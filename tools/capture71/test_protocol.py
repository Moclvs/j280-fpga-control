"""Decoder corruption/association tests; entirely offline."""
import csv
import io
import json
from pathlib import Path
import random
import tempfile
import types
import unittest
from unittest.mock import patch

from protocol import Decoder
from capture import capture, decode


def checksum_packet(data):
    packet = bytearray(data)
    check = 0
    for value in packet[2:]:
        check ^= value
    return bytes(packet + bytes([check]))


def control(seq=0, mode=3, u=-240):
    p = bytearray([0xa5, 0x5a, seq, mode])
    for value, signed in ((3211, False), (10001, False), (-1234, True), (-2345, True), (u, True), (8192, True)):
        p.extend(value.to_bytes(2, 'big', signed=signed))
    return checksum_packet(p)


def metadata(seq=0, keys=0, flags=0x1a, target=-1234, phase=65535):
    p = bytearray([0xa6, 0x6a, seq, flags])
    p.extend(keys.to_bytes(4, 'big'))
    p.extend((-116).to_bytes(2, 'big', signed=True))
    p.extend(target.to_bytes(2, 'big', signed=True))
    p.extend(phase.to_bytes(2, 'big'))
    return checksum_packet(p)


def parsed(data, sizes=None):
    rows, meta, issues = [], [], []
    d = Decoder(rows.append, meta.append, issues.append)
    pos = 0
    for n in sizes or [len(data)]:
        d.feed(data[pos:pos+n], 'host-time')
        pos += n
    d.feed(data[pos:], 'host-time')
    d.finish()
    return d, rows, meta, issues


class ProtocolTests(unittest.TestCase):
    def test_all_chunk_boundaries_and_signed_values(self):
        mask = (1 << 0) | (1 << 3) | (1 << 4) | (1 << 19) | (1 << 20) | (1 << 27) | (1 << 28)
        raw = control(255) + metadata(255, keys=mask) + control(0) + metadata(0, phase=0)
        for split in range(len(raw)+1):
            d, rows, meta, _ = parsed(raw, [split])
            self.assertEqual(d.quality['paired_frames'], 2)
            self.assertEqual(d.quality['sequence_gap_mod256'], 0)
            self.assertEqual(rows[0]['arm_target_counts'], -77.125)
            self.assertEqual(rows[0]['pos_target_counts'], -116)
            self.assertEqual(rows[0]['u'], -240)
            self.assertEqual(rows[0]['w16'], -2345)
            self.assertEqual(rows[0]['phase'], 65535)
            self.assertEqual(rows[0]['waveform'], 'triangle')
            self.assertEqual(meta[0]['keys'], ['SW1', 'SW4', 'S1', 'S16', 'UART_s', 'UART_c', 'UART_angle'])
        self.assertEqual(parsed(raw, [1]*len(raw))[0].quality['paired_frames'], 2)

    def test_noise_checksum_corruption_and_resync(self):
        bad = bytearray(metadata(3)); bad[-1] ^= 0x80
        raw = b'noise' + control(3) + bad + b'xx' + control(4) + metadata(4)
        d, rows, _, _ = parsed(raw, [1]*len(raw))
        self.assertEqual(d.quality['metadata_checksum_errors'], 1)
        self.assertEqual(d.quality['metadata_missing'], 1)
        self.assertEqual(d.quality['paired_frames'], 1)
        self.assertFalse(rows[0]['metadata_present'])
        self.assertTrue(rows[1]['metadata_present'])

    def test_missing_corrupt_control_never_pairs_wrong_metadata(self):
        bad = bytearray(control(0)); bad[-1] ^= 1
        d, rows, meta, _ = parsed(bad + metadata(0, keys=1) + control(1) + metadata(2, keys=2))
        self.assertEqual(d.quality['control_checksum_errors'], 1)
        self.assertEqual(d.quality['orphan_metadata'], 2)
        self.assertEqual(d.quality['paired_frames'], 0)
        self.assertTrue(all(not row['paired'] for row in meta))
        self.assertFalse(rows[0]['metadata_present'])

    def test_strict_adjacency(self):
        d, rows, _, _ = parsed(control(1)+b'x'+metadata(1))
        self.assertEqual(d.quality['orphan_metadata'], 1)
        self.assertFalse(rows[0]['metadata_present'])

    def test_legacy_metadata_absent_is_explicit(self):
        d, rows, meta, _ = parsed(control(0)+control(1)+control(2))
        self.assertEqual(d.summary()['metadata_state'], 'absent')
        self.assertEqual(d.quality['metadata_missing'], 3)
        self.assertFalse(meta)
        self.assertTrue(all('arm_target_counts' not in row for row in rows))

    def test_truncated_tail(self):
        raw = control(0)+metadata(0)+control(1)+metadata(1)[:10]
        d, rows, _, _ = parsed(raw)
        self.assertEqual(d.quality['trailing_bytes'], 10)
        self.assertEqual(d.quality['metadata_missing'], 1)
        self.assertEqual(len(rows), 2)
        with self.assertRaises(RuntimeError):
            d.feed(b'x')

    def test_duplicate_gap_and_wrap_are_separate(self):
        d, _, _, issues = parsed(control(254)+control(255)+control(0)+control(2)+control(2))
        self.assertEqual(d.quality['sequence_discontinuities'], 2)
        self.assertEqual(d.quality['duplicate_control_seq'], 1)
        self.assertEqual(d.quality['sequence_gap_mod256'], 256)
        self.assertEqual(len(issues), 2)

    def test_unknown_version_or_reserved_mask_is_not_trusted(self):
        for flags, mask in ((0x2a, 1), (0x13, 1), (0x1a, 1 << 29), (0x1a, 1 << 31)):
            d, rows, meta, _ = parsed(control()+metadata(flags=flags, keys=mask))
            self.assertEqual(d.quality['unsupported_metadata'], 1)
            self.assertFalse(meta[0]['supported'])
            self.assertEqual(meta[0]['keys'], [])
            self.assertFalse(rows[0]['metadata_present'])

    def test_random_chunks_match_single_chunk(self):
        raw = b''.join(control(i & 255)+metadata(i & 255, keys=i & 31) for i in range(600))
        rng = random.Random(71)
        sizes = [rng.randint(1, 173) for _ in range(len(raw)//50)]
        expected = parsed(raw)
        actual = parsed(raw, sizes)
        self.assertEqual(expected[0].summary(), actual[0].summary())
        self.assertEqual(expected[1:3], actual[1:3])


class RecorderTests(unittest.TestCase):
    def test_offline_chunk_timestamps_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as temp:
            temp = Path(temp)
            source = temp/'capture.bin'; chunks = temp/'chunks.jsonl'; out = temp/'decoded'
            raw = control(9)+metadata(9, keys=1)+control(10)
            source.write_bytes(raw)
            chunks.write_text('\n'.join(json.dumps(r) for r in [dict(offset=0, length=18, received='a'), dict(offset=18, length=len(raw)-18, received='b')]))
            args = types.SimpleNamespace(input=source, chunks=chunks, out=out)
            with patch('sys.stdout', new=io.StringIO()):
                decode(args)
            with (out/'frames.csv').open(encoding='utf-8', newline='') as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(rows[0]['received'], 'a')
            self.assertEqual(rows[0]['metadata_received'], 'b')
            self.assertEqual(rows[1]['metadata_present'], 'False')
            events = [json.loads(s) for s in (out/'events.jsonl').read_text().splitlines()]
            self.assertEqual(events[0]['keys'], ['SW1'])
            with self.assertRaises(FileExistsError):
                decode(args)

    def test_capture_fake_serial_no_writes_ready_and_normal_stop(self):
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp)/'live'
            class ReadOnlySerial:
                def __init__(self, **kw):
                    self.is_open = False
                    self.reads = 0
                def open(self):
                    assert self.dtr is False and self.rts is False
                    self.is_open = True
                @property
                def in_waiting(self):
                    return 32
                def read(self, n):
                    self.reads += 1
                    (out/'end_capture.flag').touch()
                    return control()+metadata(keys=1)
                def close(self):
                    self.is_open = False
                def write(self, data):
                    raise AssertionError('Receive-only logger attempted transmission')
            fake = types.SimpleNamespace(Serial=ReadOnlySerial)
            stdout = io.StringIO()
            with patch.dict('sys.modules', serial=fake), patch('sys.stdout', new=stdout):
                capture(types.SimpleNamespace(out=out, port='TEST', baud=115200, seconds=5))
            self.assertIn('CAPTURE_READY', stdout.getvalue())
            status = json.loads((out/'status.json').read_text())
            self.assertTrue(status['finished'] and status['serial_closed'])
            self.assertEqual(status['stop_reason'], 'end_capture.flag')
            self.assertEqual(status['paired_frames'], 1)
            self.assertEqual(status['key_reports'], 1)
            self.assertEqual((out/'capture.bin').read_bytes(), control()+metadata(keys=1))

    def test_open_failure_never_reports_ready(self):
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp)/'fail'
            class FailedSerial:
                is_open = False
                def __init__(self, **kw): pass
                def open(self): raise PermissionError('test denial')
                def close(self): pass
            stdout = io.StringIO()
            with patch.dict('sys.modules', serial=types.SimpleNamespace(Serial=FailedSerial)), patch('sys.stdout', new=stdout):
                with self.assertRaises(PermissionError):
                    capture(types.SimpleNamespace(out=out, port='TEST', baud=115200, seconds=5))
            self.assertNotIn('CAPTURE_READY', stdout.getvalue())
            status = json.loads((out/'status.json').read_text())
            self.assertEqual(status['stop_reason'], 'error')
            self.assertFalse(status['ready'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
