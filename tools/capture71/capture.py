"""J280 receive-only logger and offline decoder. Never transmits serial bytes."""
import argparse
import collections
import csv
import datetime
import hashlib
import json
import math
from pathlib import Path
import time

from protocol import CONTROL_FIELDS, Decoder

TZ = datetime.timezone(datetime.timedelta(hours=8))


def now():
    return datetime.datetime.now(TZ).isoformat()


class Recorder:
    def __init__(self, out):
        self.out = Path(out)
        # Exclusive directory creation prevents replacing a previous session.
        self.out.mkdir(parents=True, exist_ok=False)
        self.handles = {}
        try:
            for name in ('events', 'targets', 'metadata', 'issues', 'transitions'):
                self.handles[name] = (self.out/(name+'.jsonl')).open('x', encoding='utf-8')
            self.handles['frames'] = (self.out/'frames.csv').open('x', encoding='utf-8', newline='')
            self.csv = csv.DictWriter(self.handles['frames'], fieldnames=CONTROL_FIELDS, extrasaction='ignore')
            self.csv.writeheader()
        except BaseException:
            self.close()
            raise
        self.decoder = Decoder(self.control, self.metadata, lambda row: self.write('issues', row))
        self.recent = collections.deque(maxlen=3334)
        self.modes = collections.Counter()
        self.last_mode = None
        self.started = now()
        self.start_clock = time.monotonic()
        self.key_reports = 0
        self.unpaired_key_reports = 0

    def write(self, name, row):
        self.handles[name].write(json.dumps(row, ensure_ascii=False)+'\n')

    def control(self, row):
        self.csv.writerow(row)
        self.recent.append(row)
        self.modes[row['mode']] += 1
        if row['mode'] != self.last_mode:
            self.write('transitions', row)
            self.last_mode = row['mode']

    def metadata(self, row):
        self.write('metadata', row)
        if row['paired']:
            self.write('targets', {k: row[k] for k in ('frame', 'received', 'seq', 'ext_mode', 'traj_type', 'waveform', 'pos_target_counts', 'arm_target_q4', 'arm_target_counts', 'phase')})
        if row['supported'] and row['key_mask']:
            self.key_reports += 1
            self.unpaired_key_reports += int(not row['paired'])
            self.write('events', dict(row, kind='detected_press_edges',
                                    meaning='Detected debounced/scanned press edges; not proof all commands were accepted.',
                                    timing='Accumulated interval at metadata acceptance; receive time is not physical press time.'))

    def flush(self):
        for handle in self.handles.values():
            handle.flush()

    def status(self, finished=False, **extra):
        rows = list(self.recent)
        status = dict(started=self.started, updated=now(), finished=finished,
                      elapsed_s=time.monotonic()-self.start_clock, **self.decoder.summary(),
                      modes=dict(self.modes), recent_frames=len(rows), recent_modes=dict(collections.Counter(r['mode'] for r in rows)),
                      latest=rows[-1] if rows else None, key_reports=self.key_reports,
                      unpaired_key_reports=self.unpaired_key_reports,
                      metadata_note='absent means legacy or missing extension; no keys or targets are inferred', **extra)
        if rows:
            status.update(recent_u_range=[min(r['u'] for r in rows), max(r['u'] for r in rows)],
                          recent_u_rms=math.sqrt(sum(r['u']**2 for r in rows)/len(rows)),
                          recent_psi_rms=math.sqrt(sum(r['psi_deg']**2 for r in rows)/len(rows)))
        tmp = self.out/'status.tmp'
        tmp.write_text(json.dumps(status, ensure_ascii=False, indent=2), encoding='utf-8')
        tmp.replace(self.out/'status.json')
        return status

    def close(self):
        for handle in self.handles.values():
            handle.close()


def capture(args):
    import serial
    recorder = Recorder(args.out)
    ser = serial.Serial(port=None, baudrate=args.baud, timeout=.1)
    ser.port = args.port
    ser.dtr = False
    ser.rts = False
    opened = ready = False
    total = 0
    failure = None
    digest = hashlib.sha256()
    start = time.monotonic()
    next_status = start
    stop_reason = None
    try:
        with (recorder.out/'capture.bin').open('xb') as raw, (recorder.out/'chunks.jsonl').open('x', encoding='utf-8') as chunks:
            ser.open()  # Windows serial handles are opened exclusively by pyserial.
            opened = True
            while time.monotonic()-start < args.seconds:
                if (recorder.out/'end_capture.flag').exists():
                    stop_reason = 'end_capture.flag'
                    break
                data = ser.read(ser.in_waiting or 1)
                stamp = now()
                if data:
                    raw.write(data)
                    raw.flush()
                    digest.update(data)
                    chunks.write(json.dumps(dict(received=stamp, elapsed_s=time.monotonic()-start, offset=total, length=len(data)))+'\n')
                    chunks.flush()
                    total += len(data)
                    recorder.decoder.feed(data, stamp)
                    recorder.flush()
                    if not ready and recorder.decoder.quality['control_frames']:
                        recorder.status(port=args.port, baud=args.baud, opened=True, ready=True, receive_only=True)
                        print('CAPTURE_READY', args.port, stamp, str(recorder.out), flush=True)
                        ready = True
                if time.monotonic() >= next_status:
                    recorder.status(port=args.port, baud=args.baud, opened=opened, ready=ready, receive_only=True)
                    next_status = time.monotonic()+1
            else:
                stop_reason = 'duration_limit'
    except KeyboardInterrupt:
        stop_reason = 'keyboard_interrupt'
    except BaseException as exc:
        failure = repr(exc)
        stop_reason = 'error'
        raise
    finally:
        ser.close()
        recorder.decoder.finish()
        recorder.flush()
        status = recorder.status(True, port=args.port, baud=args.baud, opened=opened, ready=ready,
                                 receive_only=True, serial_closed=not ser.is_open, failure=failure,
                                 stop_reason=stop_reason, capture_sha256=digest.hexdigest())
        recorder.close()
        print('CAPTURE_CLOSED', now(), status['control_frames'], status['metadata_state'], flush=True)


def decode(args):
    source = Path(args.input).resolve()
    chunk_path = Path(args.chunks).resolve() if args.chunks else source.with_name('chunks.jsonl')
    recorder = Recorder(args.out)
    total = 0
    digest = hashlib.sha256()
    failure = None
    try:
        with source.open('rb') as raw:
            if chunk_path.exists():
                with chunk_path.open(encoding='utf-8-sig') as chunks:
                    for line in chunks:
                        chunk = json.loads(line)
                        if chunk['offset'] != total or chunk['length'] <= 0:
                            raise ValueError('Chunk offsets must be contiguous and lengths positive')
                        data = raw.read(chunk['length'])
                        if len(data) != chunk['length']:
                            raise ValueError('Chunk record extends beyond raw input')
                        digest.update(data)
                        recorder.decoder.feed(data, chunk.get('received'))
                        total += len(data)
                remainder = raw.read()
                if remainder:
                    raise ValueError('Raw input extends beyond chunk records; timestamps incomplete')
            else:
                while data := raw.read(65536):
                    digest.update(data)
                    recorder.decoder.feed(data, None)
                    total += len(data)
    except BaseException as exc:
        failure = repr(exc)
        raise
    finally:
        recorder.decoder.finish()
        recorder.flush()
        status = recorder.status(True, source=str(source), source_sha256=digest.hexdigest(),
                                 chunk_source=str(chunk_path) if chunk_path.exists() else None,
                                 offline=True, failure=failure, bytes_read=total)
        recorder.close()
    print(json.dumps({k: status[k] for k in ('control_frames', 'metadata_frames', 'paired_frames', 'metadata_missing', 'metadata_state', 'checksum_errors', 'sequence_gap_mod256', 'key_reports', 'source_sha256')}, indent=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='command', required=True)
    live = sub.add_parser('capture', help='Receive only; never sends serial commands')
    live.add_argument('--port', required=True)
    live.add_argument('--out', required=True, help='New output directory; existing directories are rejected')
    live.add_argument('--seconds', type=float, default=7200)
    live.add_argument('--baud', type=int, default=115200)
    offline = sub.add_parser('decode', help='Decode existing raw bytes without opening hardware')
    offline.add_argument('--input', required=True)
    offline.add_argument('--chunks', help='Default: chunks.jsonl next to input, when present')
    offline.add_argument('--out', required=True)
    args = ap.parse_args()
    if args.command == 'capture':
        if args.seconds <= 0:
            ap.error('--seconds must be positive')
        capture(args)
    else:
        decode(args)


if __name__ == '__main__':
    main()
