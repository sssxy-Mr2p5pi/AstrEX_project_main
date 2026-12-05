"""Hardware-free Lobot packet codec and injected, bounded transaction client.

No serial/GPIO module is imported. Transport methods MUST honor their timeout;
this module cannot interrupt an arbitrary blocking driver. Stop writes use only
the short write lock, independent of a waiting read transaction. The wire has no
transaction identifier: delayed identical-ID/command replies cannot be perfectly
correlated; drain-before-request and transaction serialization reduce that risk.
"""
from dataclasses import dataclass
from collections import deque
import math
import struct
import threading
import time
from typing import Protocol
from .validation import bounded, finite, integer

MOVE_TIME_WRITE = 1
MOVE_STOP = 12
ID_READ = 14
VIN_LIMIT_READ = 23
POSITION_READ = 28
BROADCAST_ID = 254


class ProtocolError(ValueError):
    pass


class ServoTimeout(TimeoutError):
    pass


class ServoCancelled(RuntimeError):
    pass


def _servo_id(servo_id, broadcast=False):
    return integer(servo_id, 1, BROADCAST_ID if broadcast else 253, "servo_id")


@dataclass(frozen=True)
class ServoFrame:
    servo_id: int
    command: int
    payload: bytes = b""


def encode_frame(servo_id, command, payload=b""):
    _servo_id(servo_id, broadcast=True)
    integer(command, 0, 255, "command")
    if not isinstance(payload, bytes) or len(payload) > 64:
        raise ValueError("payload must be bytes, at most 64 bytes")
    body = bytes((servo_id,len(payload)+3,command))+payload
    return b"\x55\x55"+body+bytes(((~sum(body)) & 255,))


def decode_frame(packet):
    if not isinstance(packet, bytes) or len(packet) < 6 or packet[:2] != b"\x55\x55":
        raise ProtocolError("invalid or short header")
    length = packet[3]
    if not 3 <= length <= 67 or len(packet) != length+3:
        raise ProtocolError("invalid frame length")
    if not 1 <= packet[2] <= BROADCAST_ID:
        raise ProtocolError("invalid reply ID")
    if (sum(packet[2:]) & 255) != 255:
        raise ProtocolError("checksum mismatch")
    return ServoFrame(packet[2],packet[4],packet[5:-1])


class FrameParser:
    """Incremental framing, bounded memory, checksum validation and resync."""
    def __init__(self):
        self.buffer = bytearray()
        self.rejected_frames = 0

    def feed(self, data):
        if not isinstance(data, bytes):
            raise ValueError("parser input must be bytes")
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            index = self.buffer.find(b"\x55\x55")
            if index < 0:
                self.buffer[:] = b"\x55" if self.buffer[-1:] == b"\x55" else b""
                break
            if index:
                del self.buffer[:index]
            if len(self.buffer) < 4:
                break
            length = self.buffer[3]
            if not 3 <= length <= 67:
                del self.buffer[0]
                self.rejected_frames += 1
                continue
            total = length+3
            if len(self.buffer) < total:
                # A truncated frame must not hide a complete, checksum-valid
                # reply later in the stream. A raw header alone is insufficient.
                later = self.buffer.find(b"\x55\x55",2)
                recovered = False
                while later >= 0 and len(self.buffer)-later >= 6:
                    end = later+self.buffer[later+3]+3
                    if end <= len(self.buffer):
                        try:
                            decode_frame(bytes(self.buffer[later:end]))
                        except ProtocolError:
                            pass
                        else:
                            del self.buffer[:later]
                            self.rejected_frames += 1
                            recovered = True
                            break
                    later = self.buffer.find(b"\x55\x55",later+1)
                if recovered:
                    continue
                break
            try:
                frame = decode_frame(bytes(self.buffer[:total]))
            except ProtocolError:
                del self.buffer[0]
                self.rejected_frames += 1
                continue
            frames.append(frame)
            del self.buffer[:total]
        return tuple(frames)


class ServoTransport(Protocol):
    def write(self, packet: bytes, timeout: float) -> None: ...
    def read(self, size: int, timeout: float) -> bytes: ...
    def discard_input(self) -> None: ...


class MemoryServoTransport:
    """Thread-safe test substitute; responder returns byte chunks per write."""
    def __init__(self, responder=None):
        self.responder = responder
        self.writes = []
        self._incoming = deque()
        self._condition = threading.Condition()

    def write(self, packet, timeout):
        with self._condition:
            self.writes.append(bytes(packet))
            if self.responder is not None:
                chunks = self.responder(bytes(packet))
                if isinstance(chunks, bytes):
                    chunks = (chunks,)
                self._incoming.extend(chunks or ())
            self._condition.notify_all()

    def inject(self, packet):
        with self._condition:
            self._incoming.append(bytes(packet))
            self._condition.notify_all()

    def read(self, size, timeout):
        with self._condition:
            if not self._incoming:
                self._condition.wait(timeout)
            if not self._incoming:
                return b""
            chunk = self._incoming.popleft()
            if len(chunk) > size:
                self._incoming.appendleft(chunk[size:])
            return chunk[:size]

    def discard_input(self):
        with self._condition:
            self._incoming.clear()


@dataclass(frozen=True)
class ServoTarget:
    servo_id: int
    requested_pulse: float
    sent_pulse: int
    requested_duration_s: float
    sent_duration_ms: int
    limited: bool
    state_source: str = "command_cache_not_feedback"


class ServoClient:
    def __init__(self, transport, *, pulse_limits=None, poll_interval=0.005):
        self.transport = transport
        self.poll_interval = bounded(poll_interval, 0.0001, 0.05, "poll_interval")
        self.pulse_limits = dict(pulse_limits or {1:(0,1000),2:(0,700),3:(470,1000)})
        for servo_id, (low,high) in self.pulse_limits.items():
            _servo_id(servo_id)
            integer(low,0,1000,"pulse lower")
            integer(high,low,1000,"pulse upper")
        self.command_cache = {}
        self._read_lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._cancel = threading.Event()
        self._generation = 0

    @property
    def generation(self):
        with self._state_lock:
            return self._generation

    @property
    def cancelled(self):
        return self._cancel.is_set()

    @staticmethod
    def _check_cancel(*events):
        if any(event is not None and event.is_set() for event in events):
            raise ServoCancelled("servo operation cancelled")

    def _write(self, packet, deadline, *, cancel=None, allow_cancelled=False, generation=None):
        remaining = deadline-time.monotonic()
        if remaining <= 0 or not self._write_lock.acquire(timeout=max(0,remaining)):
            raise ServoTimeout("write deadline expired")
        try:
            if not allow_cancelled:
                self._check_cancel(self._cancel,cancel)
                with self._state_lock:
                    if generation is not None and generation != self._generation:
                        raise ServoCancelled("write invalidated by stop or new session")
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise ServoTimeout("write deadline expired")
            self.transport.write(packet,remaining)
            if time.monotonic() > deadline:
                raise ServoTimeout("transport write completed after deadline")
        finally:
            self._write_lock.release()

    def set_position(self, servo_id, pulse, duration_s, *, clamp=False, timeout=0.1, expected_generation=None):
        _servo_id(servo_id)
        if servo_id not in self.pulse_limits:
            raise ValueError("servo has no configured command limits")
        requested = finite(pulse,"pulse")
        duration_s = finite(duration_s,"duration_s")
        low,high = self.pulse_limits[servo_id]
        if clamp:
            pulse = max(low,min(high,requested))
            duration = max(0.010,min(30.0,duration_s))
        else:
            pulse = bounded(requested,low,high,"pulse")
            duration = bounded(duration_s,0.010,30.0,"duration_s")
        sent, milliseconds = int(pulse), int(round(duration*1000))
        target = ServoTarget(servo_id,requested,sent,duration_s,milliseconds,
                            requested != pulse or duration_s != duration)
        deadline = time.monotonic()+bounded(timeout,0.0001,30,"timeout")
        with self._state_lock:
            generation = self._generation if expected_generation is None else expected_generation
        try:
            self._write(encode_frame(servo_id,MOVE_TIME_WRITE,struct.pack("<HH",sent,milliseconds)),deadline,generation=generation)
        except Exception:
            with self._state_lock:
                self.command_cache.pop(servo_id,None)
            raise
        with self._state_lock:
            if generation != self._generation or self._cancel.is_set():
                raise ServoCancelled("target invalidated by cancellation")
            self.command_cache[servo_id] = target
        return target

    def stop(self, servo_id, *, timeout=0.1):
        _servo_id(servo_id)
        timeout=bounded(timeout,0.0001,30,"timeout")
        with self._state_lock:
            self._generation += 1
            self.command_cache.pop(servo_id,None)
        deadline = time.monotonic()+bounded(timeout,0.0001,30,"timeout")
        self._write(encode_frame(servo_id,MOVE_STOP),deadline,allow_cancelled=True)
        # This confirms a stop packet was written, not that the mechanism stopped.

    def cancel(self, servo_ids=(1,2,3), *, timeout=0.1):
        ids = tuple(servo_ids)
        for servo_id in ids:
            _servo_id(servo_id)
        timeout = bounded(timeout,0.0001,30,"timeout")
        self._cancel.set()
        with self._state_lock:
            self._generation += 1
            for servo_id in ids:
                self.command_cache.pop(servo_id,None)
        deadline = time.monotonic()+timeout
        errors = []
        for servo_id in ids:
            try:
                self._write(encode_frame(servo_id,MOVE_STOP),deadline,allow_cancelled=True)
            except Exception as exc:
                errors.append(exc)
        if errors:
            raise ServoTimeout("one or more stop writes failed") from errors[0]

    def reset_cancel(self):
        """Explicit new session; callers must independently establish safe state."""
        with self._state_lock:
            self._generation += 1
            self._cancel.clear()
            self.command_cache.clear()

    def request(self, servo_id, command, *, payload_size, timeout=0.1, cancel=None):
        _servo_id(servo_id,broadcast=True)
        integer(command,0,255,"command")
        integer(payload_size,0,64,"payload_size")
        deadline = time.monotonic()+bounded(timeout,0.0001,30,"timeout")
        acquired = False
        with self._state_lock:
            generation = self._generation
        try:
            while not acquired:
                self._check_cancel(self._cancel,cancel)
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise ServoTimeout("transaction deadline expired")
                acquired = self._read_lock.acquire(timeout=min(remaining,self.poll_interval))
            self._check_cancel(self._cancel,cancel)
            self.transport.discard_input()
            parser = FrameParser()
            self._write(encode_frame(servo_id,command),deadline,cancel=cancel,generation=generation)
            while True:
                self._check_cancel(self._cancel,cancel)
                with self._state_lock:
                    if generation != self._generation:
                        raise ServoCancelled("read result belongs to an invalidated generation")
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise ServoTimeout("no valid matching reply before deadline")
                data = self.transport.read(256,min(remaining,self.poll_interval))
                if time.monotonic() > deadline:
                    raise ServoTimeout("transport reply arrived after deadline")
                for frame in parser.feed(data):
                    if (frame.servo_id == servo_id or servo_id == BROADCAST_ID and frame.servo_id != BROADCAST_ID):
                        if frame.command == command and len(frame.payload) == payload_size:
                            self._check_cancel(self._cancel,cancel)
                            with self._state_lock:
                                if generation != self._generation:
                                    raise ServoCancelled("reply invalidated by stop or cancel")
                            return frame
        finally:
            if acquired:
                self._read_lock.release()

    def read_id(self, servo_id, *, timeout=0.1, cancel=None):
        # Directed ID is intentional: no implicit multi-device broadcast discovery.
        _servo_id(servo_id)
        frame = self.request(servo_id,ID_READ,payload_size=1,timeout=timeout,cancel=cancel)
        if frame.payload[0] != servo_id:
            raise ProtocolError("ID payload does not match responding servo")
        return frame.payload[0]

    def read_position(self, servo_id, *, timeout=0.1, cancel=None):
        frame = self.request(servo_id,POSITION_READ,payload_size=2,timeout=timeout,cancel=cancel)
        return struct.unpack("<h",frame.payload)[0]

    def read_vin_limit(self, servo_id, *, timeout=0.1, cancel=None):
        frame = self.request(servo_id,VIN_LIMIT_READ,payload_size=4,timeout=timeout,cancel=cancel)
        return struct.unpack("<HH",frame.payload)
