"""Streaming, receive-only J280 v71/legacy decoder. No hardware dependencies."""
from collections import Counter

MODES = ('IDLE', 'SWING', 'CATCH', 'HOLD', 'FAULT')
EXT_MODES = ('NORMAL', 'POSITION', 'TRAJECTORY')
WAVES = ('sine', 'sinc', 'triangle', 'smooth_square')
KEY_NAMES = tuple('SW%d' % n for n in range(1, 5)) + tuple('S%d' % n for n in range(1, 17)) + tuple('UART_' + k for k in 'sxnptadc') + ('UART_angle',)
CONTROL_FIELDS = ['frame', 'received', 'offset', 'seq', 'mode', 'mode_code', 'code', 'enc', 'psi_bam', 'psi_deg', 'w16', 'u', 'energy_q12', 'E', 'metadata_present', 'metadata_received', 'protocol_version', 'ext_mode', 'traj_type', 'waveform', 'key_mask', 'pos_target_counts', 'arm_target_q4', 'arm_target_counts', 'phase']


class Decoder:
    """Pair metadata only with the immediately preceding adjacent control frame.

    A key mask is a set of detected press edges accumulated by the FPGA, not a
    count or a guarantee that a command was accepted. Host receive times describe
    UART reception, not physical key closure. No target is inferred for legacy.
    """
    def __init__(self, on_control=None, on_metadata=None, on_issue=None):
        self.on_control = on_control or (lambda row: None)
        self.on_metadata = on_metadata or (lambda row: None)
        self.on_issue = on_issue or (lambda row: None)
        self.buffer = bytearray()
        self.offset = 0
        self.pending = None
        self.previous_seq = None
        self.quality = Counter(bytes=0, control_frames=0, metadata_frames=0, paired_frames=0,
                               metadata_missing=0, orphan_metadata=0, checksum_errors=0,
                               control_checksum_errors=0, metadata_checksum_errors=0,
                               sequence_gap_mod256=0, sequence_discontinuities=0,
                               duplicate_control_seq=0, discarded_bytes=0, trailing_bytes=0,
                               unsupported_metadata=0, invalid_control_mode=0)
        self.finished = False

    def _issue(self, kind, **values):
        self.on_issue(dict(kind=kind, **values))

    def _emit_pending(self):
        if self.pending is not None:
            self.pending['metadata_present'] = False
            self.quality['metadata_missing'] += 1
            self.on_control(self.pending)
            self.pending = None

    def feed(self, data, received=None):
        if self.finished:
            raise RuntimeError('Decoder already finished')
        self.quality['bytes'] += len(data)
        self.buffer.extend(data)
        while len(self.buffer) >= 2:
            header = bytes(self.buffer[:2])
            size = 17 if header == b'\xa5\x5a' else 15 if header == b'\xa6\x6a' else 0
            if not size:
                del self.buffer[0]
                self.offset += 1
                self.quality['discarded_bytes'] += 1
                continue
            if len(self.buffer) < size:
                break
            packet = bytes(self.buffer[:size])
            check = 0
            for value in packet[2:-1]:
                check ^= value
            if check != packet[-1]:
                self.quality['checksum_errors'] += 1
                key = 'control_checksum_errors' if size == 17 else 'metadata_checksum_errors'
                self.quality[key] += 1
                self._issue('checksum_error', packet_type='control' if size == 17 else 'metadata', offset=self.offset, received=received)
                del self.buffer[0]
                self.offset += 1
                self.quality['discarded_bytes'] += 1
                continue
            packet_offset = self.offset
            del self.buffer[:size]
            self.offset += size
            if size == 17:
                self._control(packet, packet_offset, received)
            else:
                self._metadata(packet, packet_offset, received)

    def _control(self, packet, offset, received):
        self._emit_pending()
        seq = packet[2]
        if self.previous_seq is not None:
            gap = (seq - self.previous_seq - 1) & 255
            if gap:
                self.quality['sequence_discontinuities'] += 1
                self.quality['sequence_gap_mod256'] += gap
                self.quality['duplicate_control_seq'] += int(seq == self.previous_seq)
                self._issue('control_sequence_discontinuity', previous=self.previous_seq, seq=seq,
                            gap_mod256=gap, offset=offset, received=received,
                            note='Loss, duplication, reset or restart cannot be distinguished by 8-bit sequence alone.')
        self.previous_seq = seq
        word = lambda i, signed=False: int.from_bytes(packet[i:i+2], 'big', signed=signed)
        mode = packet[3]
        if mode >= len(MODES):
            self.quality['invalid_control_mode'] += 1
        self.pending = dict(frame=self.quality['control_frames'], received=received, offset=offset,
                            seq=seq, mode=MODES[mode] if mode < len(MODES) else 'UNKNOWN_%d' % mode,
                            mode_code=mode, code=word(4), enc=word(6), psi_bam=word(8, True),
                            psi_deg=word(8, True)*360/65536, w16=word(10, True), u=word(12, True),
                            energy_q12=word(14, True), E=word(14, True)/4096)
        self.quality['control_frames'] += 1

    def _metadata(self, packet, offset, received):
        word = lambda i, signed=False: int.from_bytes(packet[i:i+2], 'big', signed=signed)
        flags = packet[3]
        version, ext, wave = flags >> 4, flags & 3, (flags >> 2) & 3
        mask = int.from_bytes(packet[4:8], 'big')
        supported = version == 1 and ext < 3 and (mask >> len(KEY_NAMES)) == 0
        adjacent = self.pending is not None and self.pending['offset'] + 17 == offset
        paired = bool(supported and adjacent and self.pending['seq'] == packet[2])
        metadata = dict(received=received, offset=offset, seq=packet[2], flags=flags,
                        protocol_version=version, supported=supported, paired=paired,
                        frame=self.pending['frame'] if paired else None,
                        ext_mode=EXT_MODES[ext] if ext < 3 else 'UNKNOWN_3',
                        traj_type=wave, waveform=WAVES[wave], key_mask=mask,
                        keys=[name for bit, name in enumerate(KEY_NAMES) if mask & (1 << bit)] if supported else [],
                        pos_target_counts=word(8, True), arm_target_q4=word(10, True),
                        arm_target_counts=word(10, True)/16, phase=word(12))
        self.quality['metadata_frames'] += 1
        if not supported:
            self.quality['unsupported_metadata'] += 1
            self._issue('unsupported_metadata', offset=offset, received=received, flags=flags, key_mask=mask)
        if paired:
            self.quality['paired_frames'] += 1
            row = self.pending
            self.pending = None
            row.update({k: v for k, v in metadata.items() if k not in ('received', 'offset', 'seq', 'flags', 'supported', 'paired', 'frame', 'keys')})
            row.update(metadata_present=True, metadata_received=received)
            self.on_control(row)
        else:
            self.quality['orphan_metadata'] += 1
            self._issue('orphan_metadata', offset=offset, received=received, seq=packet[2], supported=supported)
            self._emit_pending()
        self.on_metadata(metadata)

    def finish(self):
        if not self.finished:
            self._emit_pending()
            self.quality['trailing_bytes'] = len(self.buffer)
            if self.buffer:
                self._issue('trailing_partial_or_noise', offset=self.offset, bytes=len(self.buffer))
            self.finished = True

    def summary(self):
        state = 'absent' if not self.quality['metadata_frames'] else 'present' if self.quality['paired_frames'] else 'unpaired_or_unsupported'
        return dict(self.quality, metadata_state=state, pending_control=self.pending is not None,
                    sequence_counter_note='8-bit accepted-transmission sequence: continuity does not prove every FPGA control sample was sent; discontinuity is not an exact lost-sample count or proof of reset.')
