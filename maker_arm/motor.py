"""RobStride motor behind the Motor seam: one CAN ID = one Motor. Commands are async, queries
are sync, feedback is timestamped. Everything RobStride-specific that the arm layer needs lives
here (frame routing, fault query, RUN_MODE check, mode bits, CAN-timeout watchdog, firmware
parameter support); protocol.py stays a pure codec.

Fault evidence is preserved: once a motor reports a fault (fault word or feedback fault flag),
every command that would clear it is refused until the caller explicitly runs clear_fault().
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass, field, replace
import weakref
from contextlib import contextmanager
from typing import TYPE_CHECKING, NamedTuple, Optional, Union

from . import protocol
from .errors import ArmError, ConnectError, FaultLatched, ParamTimeout, RouteUnverified, StateError
from .transport.base import CanBackend

if TYPE_CHECKING:
    from .config import JointConfig

log = logging.getLogger(__package__)

MODELS: tuple[str, ...] = tuple(protocol.MOTOR_PARAMS)
DEFAULT_MODEL = "RS00"
KP_RANGE = (protocol.KP_MIN, protocol.KP_MAX)
KD_RANGE = (protocol.KD_MIN, protocol.KD_MAX)
ID_RANGE = (1, 127)
ID_SETTLE_S = 0.05      # after an id write, before the motor is asked on its new id
# set_id refuses a motor whose fresh feedback shows more than this: it may be energized. A de-energized motor at rest
# reads about 0.004 N*m and up to 0.08 rad/s (one torque step of the MIT frame is 0.007-0.008 N*m).
SET_ID_MAX_TORQUE_NM = 0.03
SET_ID_MAX_VELOCITY = 0.3   # rad/s
DEFAULT_HOST_ID = protocol.HOST_CAN_ID

# Parameter replies on the host ID name no motor, so reads and writes on one bus run one at a time.
_param_locks: "weakref.WeakKeyDictionary[CanBackend, threading.Lock]" = weakref.WeakKeyDictionary()
_param_locks_guard = threading.Lock()


def _param_lock(backend: CanBackend) -> threading.Lock:
    with _param_locks_guard:
        return _param_locks.setdefault(backend, threading.Lock())


def route(can_id: int, data: bytes, host_id: int = DEFAULT_HOST_ID) -> Optional[int]:
    """Motor ID a received frame belongs to, or None. Parameter replies carry it in the CAN ID
    (their data[0] is a register byte); MIT replies arrive on the host ID with it in data[0]."""
    if getattr(can_id, "extended", False) or not 0 <= can_id <= 0x7FF:
        return None
    if can_id & 0x700 in (0x300, 0x400):
        return can_id & 0xFF
    if can_id == host_id and data:
        return data[0]
    return None


@dataclass(frozen=True)
class MotorFeedback:
    """One feedback sample, motor coordinates."""
    motor_id: int
    position: float                # rad
    velocity: float                # rad/s
    torque: float                  # N·m
    temperature: float             # °C, hottest sensor
    temperatures: dict = field(default_factory=dict)
    enabled: Optional[bool] = None  # None: old firmware reports no mode bits
    warning: bool = False
    mode: int = 0                  # RobStride: 0 reset, 1 calibration, 2 run
    fault_flag: bool = False
    received_at: float = field(default_factory=time.monotonic, compare=False, repr=False)


@dataclass(frozen=True)
class MotorStatus:
    motor_id: int
    has_fault: bool
    code: int                      # MIT fault word, see protocol.FAULT_BITS
    text: str                      # "" when healthy
    enabled: Optional[bool] = None  # the fault-status reply carries no mode


class ParamSpec(NamedTuple):
    index: int
    dtype: str
    doc: str


class Motor:
    MODE_FAULT_TICKS = 5   # consecutive health checks a motor may report mode != run
    PARAMS: dict[str, ParamSpec] = {
        "run_mode": ParamSpec(protocol.ParamIndex.RUN_MODE, "u8", "control mode, 0 = MIT"),
        "mech_pos": ParamSpec(protocol.ParamIndex.MECH_POS, "f", "mechanical position, rad"),
        "can_timeout": ParamSpec(protocol.ParamIndex.CAN_TIMEOUT, "u32",
                                 "CAN timeout, 20 ticks per ms; 0 disables the watchdog"),
    }

    def __init__(self, joint: "JointConfig", backend: CanBackend, host_id: int = DEFAULT_HOST_ID):
        self.joint = joint
        self.motor_id = joint.motor_id
        self._backend = backend
        self._host_id = host_id
        self.params = protocol.MOTOR_PARAMS[joint.model]
        self._feedback: Optional[MotorFeedback] = None
        self._feedback_sequence = 0
        self._status: Optional[MotorStatus] = None
        self._status_time: Optional[float] = None
        self._status_sequence = 0
        self._latched: Optional[str] = None
        self._query_lock = threading.Lock()
        self._param_event = threading.Event()
        self._param_reply: Optional[protocol.ParamReply] = None
        self._param_expect: Optional[int] = None
        self._mode_bad = 0
        # None = unknown, True/False after probe_params(). Typed parameter access needs
        # RS00 >= 0.0.3.27 / RS02 >= 0.2.3.32; that firmware also reports mode/fault bits.
        self.params_supported: Optional[bool] = None

    @property
    def torque_limit(self) -> float:
        """Largest torque the MIT frame can carry for this model, N·m."""
        return self.params.t_max

    # -- receive path (invoked by the RX dispatcher) --
    def handle_frame(self, can_id: int, data: bytes) -> None:
        received_at = time.monotonic()
        msg = protocol.parse_frame(can_id, data, self.params, self._host_id)
        if msg is None or msg.motor_id != self.motor_id:
            return
        if isinstance(msg, protocol.MotorFeedback):
            self._feedback = MotorFeedback(
                motor_id=msg.motor_id, position=msg.position, velocity=msg.velocity,
                torque=msg.torque, temperature=msg.temperature,
                temperatures={"motor": msg.temperature},
                enabled=(msg.mode == protocol.MODE_RUN) if self.params_supported else None,
                warning=msg.warning_flag, mode=msg.mode, fault_flag=msg.fault_flag, received_at=received_at)
            self._feedback_sequence += 1
            if msg.fault_flag and self._latched is None:
                self._latched = "feedback fault flag set"
        elif isinstance(msg, protocol.FaultStatus):
            self._status = MotorStatus(msg.motor_id, msg.has_fault, msg.word,
                                       msg.text if msg.has_fault else "")
            self._status_time = received_at
            self._status_sequence += 1
            if msg.has_fault and self._latched is None:
                self._latched = f"fault word 0x{msg.word:08X} ({msg.text})"
        elif isinstance(msg, protocol.ParamReply):
            if not msg.write and msg.index == self._param_expect:
                self._param_reply = msg
                self._param_event.set()

    # -- cached state --
    @property
    def feedback(self) -> Optional[MotorFeedback]:
        return self._feedback

    @property
    def feedback_time(self) -> Optional[float]:
        """Monotonic host time of the last feedback, or None before the first reply."""
        fb = self._feedback
        return fb.received_at if fb else None

    @property
    def feedback_age(self) -> float:
        received = self.feedback_time
        return math.inf if received is None else time.monotonic() - received

    @property
    def feedback_sequence(self) -> int:
        """Monotonic count used to distinguish a fresh reply from cached feedback."""
        return self._feedback_sequence

    @property
    def status(self) -> Optional[MotorStatus]:
        return self._status

    @property
    def status_time(self) -> Optional[float]:
        """Monotonic host time of the last fault-status reply."""
        return self._status_time

    @property
    def status_age(self) -> float:
        return math.inf if self._status_time is None else time.monotonic() - self._status_time

    @property
    def fault_latched(self) -> Optional[str]:
        """Reason a fault was latched, or None."""
        return self._latched

    @property
    def watchdog_released(self) -> bool:
        """Does the motor report only the state its CAN watchdog leaves after commands stopped?
        Never on RobStride: the timeout puts it in reset mode with no fault, which reads as torque off."""
        return False

    def reset_cache(self) -> None:
        self._feedback = None
        self._status = None
        self._status_time = None
        self._latched = None
        self._mode_bad = 0

    def _send(self, frame) -> None:
        self._backend.send(*frame, extended=False)

    # -- async commands --
    def enable(self) -> None:
        self._mode_bad = 0
        self._send(protocol.encode_enable(self.motor_id))

    def disable(self) -> None:
        self._send(protocol.encode_disable(self.motor_id))

    def send_command(self, pos: float, vel: float, kp: float, kd: float, tau: float) -> None:
        self._send(protocol.encode_control(self.motor_id, pos, vel, kp, kd, tau, self.params))

    def _wait_feedback(self, sequence: int, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while self._feedback_sequence == sequence and time.monotonic() < deadline:
            time.sleep(0.0005)
        return self._feedback_sequence != sequence

    def _wait_quiet(self, quiet: float = 0.005, limit: float = 0.05) -> None:
        """Let late replies to earlier requests arrive, so the next reply answers ours (MIT
        replies carry no transaction ID)."""
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline:
            sequence = self._feedback_sequence
            time.sleep(quiet)
            if self._feedback_sequence == sequence:
                return

    def preload(self, pos: float, timeout: float = 0.05) -> bool:
        """Zero-gain command at ``pos`` (motor coordinates); True once the motor replies."""
        if not math.isfinite(pos):
            return False
        self._wait_quiet()
        sequence = self._feedback_sequence
        self.send_command(pos, 0.0, 0.0, 0.0, 0.0)
        return self._wait_feedback(sequence, timeout)

    def enable_confirmed(self, timeout: float = 0.05) -> bool:
        """Enable; True once a reply arrives that confirms torque on (any reply on old firmware)."""
        sequence = self._feedback_sequence
        self.enable()
        return self._wait_feedback(sequence, timeout) and self.confirms("enabled")

    def poll_status(self) -> None:
        """Send a non-clearing fault query; the reply updates status."""
        self._send(protocol.encode_fault_query(self.motor_id))

    def request_state(self) -> None:
        """Request feedback without changing torque state.

        That frame also clears faults, so it is refused once a fault is latched.
        """
        if self._latched is not None:
            raise FaultLatched(f"motor {self.motor_id}: {self._latched}; not sending a fault-clearing read")
        self._send(protocol.encode_clear_fault(self.motor_id))

    # -- sync queries --
    def check(self, timeout: float = 0.05, attempts: int = 3) -> MotorStatus:
        """Fresh, non-clearing fault query. Never changes torque; does not refresh feedback."""
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        with self._query_lock:
            for _ in range(attempts):
                sequence = self._status_sequence
                self.poll_status()
                deadline = time.monotonic() + timeout
                while self._status_sequence == sequence and time.monotonic() < deadline:
                    time.sleep(0.0005)
                if self._status_sequence != sequence:
                    return self._status
        raise ParamTimeout(f"motor {self.motor_id} fault query timed out")

    def read_state(self, timeout: float = 0.05, attempts: int = 3) -> MotorFeedback:
        """Fresh feedback (not cached). Raises ParamTimeout after every attempt misses.

        RobStride's state read also clears faults, so it raises FaultLatched once a fault is
        latched; run check() first so a fault the motor reports is latched, not cleared.
        """
        for attempt in range(attempts):
            sequence = self._feedback_sequence
            self.request_state()
            deadline = time.monotonic() + timeout
            while self._feedback_sequence == sequence and time.monotonic() < deadline:
                time.sleep(0.0005)
            if self._feedback_sequence != sequence:
                return self._feedback
            if attempt + 1 < attempts:
                time.sleep(0.05)
        raise ParamTimeout(f"motor {self.motor_id} did not reply to a state request")

    def validate(self, timeout: float = 0.12) -> None:
        """Connect-time check: firmware with parameter access must be in MIT control mode."""
        if self.probe_params(timeout, attempts=2):
            run_mode = self.read_param("run_mode", timeout=timeout)
            if run_mode != 0:
                raise ConnectError(f"motor {self.motor_id} RUN_MODE is {run_mode}, not 0 (MIT control)")

    def confirms(self, expected: str) -> bool:
        """Does the latest feedback confirm "enabled" / "disabled"? Old firmware has no mode
        bits, so any reply counts there."""
        want = {"enabled": protocol.MODE_RUN, "disabled": protocol.MODE_RESET}[expected]
        fb = self._feedback
        if fb is None:
            return False
        return not self.params_supported or fb.mode == want

    def health_problem(self) -> Optional[str]:
        """Per-tick check while enabled: the motor left run mode for MODE_FAULT_TICKS ticks.
        Mode bits only exist on firmware with parameter access (old firmware reports 0); calibration
        (1) and undefined (3) modes are never legitimate."""
        fb = self._feedback
        if fb is None:
            return None
        bad = fb.mode in (protocol.MODE_CALIBRATION, 3) or (
            bool(self.params_supported) and fb.mode != protocol.MODE_RUN)
        self._mode_bad = self._mode_bad + 1 if bad else 0
        if self._mode_bad >= self.MODE_FAULT_TICKS:
            return f"left run mode (mode={fb.mode} for {self._mode_bad} ticks)"
        return None

    # -- operator actions --
    def clear_fault(self) -> None:
        """Explicit operator action: clear the motor fault and the latched evidence."""
        self._latched = None
        self._send(protocol.encode_clear_fault(self.motor_id))

    def set_zero(self) -> None:
        """Make the current position the motor's zero. Persists in the motor."""
        self._send(protocol.encode_set_zero(self.motor_id))

    def set_id(self, new_id: int, timeout: float = 0.5, torque_off_confirmed: bool = False) -> None:
        """Change the motor's CAN ID to new_id (MIT command 7: FF x6, new ID, FA). Persistent.

        Before the write the motor is read afresh, whatever this object cached. Refused when it does not answer,
        reports a fault, reports torque on, or (firmware that cannot report torque state) without
        ``torque_off_confirmed`` from a caller who made sure it is de-energized; and in every case when its
        feedback shows more than SET_ID_MAX_TORQUE_NM of torque or SET_ID_MAX_VELOCITY of motion. Refused when
        anything answers on new_id. After the write the motor must answer on new_id and nothing on its old id; a
        motor still answering on the old ID took the frame without applying it (StateError: power-cycle it and scan).
        """
        lo, hi = ID_RANGE
        if not lo <= new_id <= hi:
            raise ValueError(f"motor id must be in [{lo}, {hi}], got {new_id}")
        if new_id == self.motor_id:
            return
        label, old_id = self.joint.label, self.motor_id
        step = min(timeout, 0.12)
        probe = Motor(replace(self.joint, motor_id=new_id), self._backend, self._host_id)
        backend, previous = self._backend, self._backend.recv_callback

        def tap(can_id, data):          # replies on either id reach this motor and the probe, then the owner
            self.handle_frame(can_id, data)
            probe.handle_frame(can_id, data)
            if previous is not None and previous != self.handle_frame:
                previous(can_id, data)

        backend.set_recv_callback(tap)
        try:
            status = self.check(step)
            if status.has_fault:
                raise StateError(f"{label}: the motor reports a fault ({status.text}); clear it first")
            if self.params_supported is None:
                self.probe_params(step, attempts=2)   # firmware with parameter access reports torque state
            readings = [self.read_state(step)]
            time.sleep(0.02)
            readings.append(self.read_state(step))
            if any(r.enabled for r in readings):
                raise StateError(f"{label}: the motor reports torque on; disable it before changing its id")
            if readings[-1].enabled is None and not torque_off_confirmed:
                raise StateError(f"{label}: this firmware does not report whether torque is on. Make sure the motor "
                                 "is de-energized, then confirm (torque_off_confirmed=True; the CLI asks)")
            torque = max(abs(r.torque) for r in readings)
            velocity = max(abs(r.velocity) for r in readings)
            if torque > SET_ID_MAX_TORQUE_NM:
                raise StateError(f"{label}: the motor reads {torque:.3f} N*m (a de-energized motor reads under "
                                 f"{SET_ID_MAX_TORQUE_NM} N*m): it may be energized; not changing its id")
            if velocity > SET_ID_MAX_VELOCITY:
                raise StateError(f"{label}: the motor is moving ({velocity:.2f} rad/s); let it come to rest")
            if self._answers(probe, step):
                raise ArmError(f"motor ID {new_id} already answers on the bus")
            self._send(protocol.encode_set_id(old_id, new_id))
            time.sleep(ID_SETTLE_S)
            on_new, on_old = self._answers(probe, step), self._answers(self, step)
            if on_new and not on_old:
                self.motor_id = new_id
                return
            if on_new:
                raise RouteUnverified(f"{label}: ID {old_id} and ID {new_id} both answer after the id write: another "
                                 "motor answers on one of them; the joint keeps its old id. Power-cycle and scan")
            if on_old:
                raise StateError(f"{label}: the motor still answers on ID {old_id}; if the change was taken it "
                                 "applies after a power cycle, so power-cycle it and scan")
            raise StateError(f"{label}: the motor answers on neither ID {old_id} nor ID {new_id} after the id "
                             "write; power-cycle it and scan")
        finally:
            backend.set_recv_callback(previous)

    @staticmethod
    def _answers(motor: "Motor", timeout: float) -> bool:
        try:
            motor.check(timeout)
            return True
        except ParamTimeout:
            return False

    def arm_watchdog(self, timeout_ms: int, timeout: float = 0.12) -> Optional[int]:
        """Set and verify the motor-side CAN timeout. Returns the previous value as the restore
        token, or None when the firmware has no parameter access."""
        if not self.params_supported:
            log.warning("%s: firmware has no parameter access (needs RS00 >=0.0.3.27 / RS02 >=0.2.3.32); "
                        "running without its %d ms motor watchdog", self.joint.label, timeout_ms)
            return None
        ticks = timeout_ms * protocol.CAN_TIMEOUT_TICKS_PER_MS
        original = self.read_param("can_timeout", timeout=timeout)
        try:
            readback = self.write_param("can_timeout", ticks, timeout=timeout)
            if readback != ticks:
                raise ConnectError(f"{self.joint.label}: CAN timeout read back {readback}, expected {ticks}")
        except BaseException:
            try:
                self.restore_watchdog(original, timeout)
            except Exception as e:
                log.error("could not restore %s CAN timeout: %s", self.joint.label, e)
            raise
        return original

    def restore_watchdog(self, token: int, timeout: float = 0.12) -> None:
        self.write_param("can_timeout", token, timeout=timeout)

    # -- engineering --
    def _param(self, name_or_index: Union[str, int], dtype: Optional[str]) -> tuple[int, str]:
        if isinstance(name_or_index, str):
            if name_or_index not in self.PARAMS:
                raise ValueError(f"unknown parameter {name_or_index!r} (known: {sorted(self.PARAMS)})")
            spec = self.PARAMS[name_or_index]
            return spec.index, dtype or spec.dtype
        for spec in self.PARAMS.values():
            if spec.index == name_or_index:
                return spec.index, dtype or spec.dtype
        return int(name_or_index), dtype or "f"

    @contextmanager
    def _host_param_replies(self, index: int):
        """While a read or write of ``index`` is in flight, take its reply if it comes on the host
        ID (no motor ID in it) before routing hands it to the motor its first byte names."""
        with _param_lock(self._backend):
            previous = self._backend.recv_callback

            def receive(can_id, data):
                reply = protocol.parse_host_param_reply(can_id, data, index, self._host_id)
                if reply is None:
                    if previous is not None:
                        previous(can_id, data)
                elif self._param_expect == index:
                    self._param_reply = reply
                    self._param_event.set()

            self._backend.set_recv_callback(receive)
            try:
                yield
            finally:
                self._backend.set_recv_callback(previous)

    def read_param(self, name_or_index: Union[str, int], dtype: Optional[str] = None, timeout: float = 0.12):
        index, dtype = self._param(name_or_index, dtype)
        with self._query_lock, self._host_param_replies(index):
            self._param_event.clear()
            self._param_reply = None
            self._param_expect = index
            try:
                self._send(protocol.encode_read_param(self.motor_id, index))
                if not self._param_event.wait(timeout):
                    raise ParamTimeout(
                        f"motor {self.motor_id} read param 0x{index:04X} timed out after {timeout}s")
                return self._param_reply.value(dtype)
            finally:
                self._param_expect = None

    def write_param(self, name_or_index: Union[str, int], value, dtype: Optional[str] = None,
                    timeout: float = 0.12, save: bool = False):
        """Write a parameter and return the read-back value (raises ParamTimeout)."""
        if save:
            raise ArmError("saving parameters to flash is not supported over the RobStride MIT protocol")
        index, dtype = self._param(name_or_index, dtype)
        with self._host_param_replies(index):   # a write acknowledgement on the host ID is dropped
            self._send(protocol.encode_write_param(self.motor_id, index, value, dtype))
            time.sleep(0.005)
        return self.read_param(index, dtype, timeout)

    def probe_params(self, timeout: float = 0.12, attempts: int = 2) -> bool:
        """Detect typed parameter support (newer firmware). Read-only."""
        self.params_supported = False
        for _ in range(attempts):
            try:
                self.read_param("run_mode", timeout=timeout)
                self.params_supported = True
                break
            except ParamTimeout:
                continue
        return self.params_supported

    def disable_confirmed(self, timeout: float = 0.05, attempts: int = 3) -> bool:
        """Disable and confirm the reply (and mode 0 where the firmware reports mode)."""
        for _ in range(attempts):
            sequence = self._feedback_sequence
            self.disable()
            deadline = time.monotonic() + timeout
            while self._feedback_sequence == sequence and time.monotonic() < deadline:
                time.sleep(0.0005)
            if self._feedback_sequence != sequence and self.confirms("disabled"):
                return True
        return False
