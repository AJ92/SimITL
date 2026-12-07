"""Pure-Python Betaflight Blackbox v2 (.bbl) decoder & SYS_ID waveform segmenter.

Supports all standard Betaflight Blackbox v2 I/P/S/E frame encodings and
predictors, with zero external binary dependencies.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import numpy as np


# Betaflight Blackbox encoding IDs
ENC_SIGNED_VB = 0
ENC_UNSIGNED_VB = 1
ENC_NEG_14BIT = 3
ENC_TAG8_8SVB = 6
ENC_TAG2_3S32 = 7
ENC_TAG8_4S16 = 8
ENC_NULL = 9
ENC_TAG2_3SVARIABLE = 10

# Betaflight Blackbox predictor IDs
PRED_0 = 0
PRED_PREVIOUS = 1
PRED_STRAIGHT_LINE = 2
PRED_AVERAGE_2 = 3
PRED_MINTHROTTLE = 4
PRED_MOTOR_0 = 5
PRED_INC = 6
PRED_HOME_COORD = 7
PRED_1500 = 8
PRED_VBATREF = 9
PRED_LAST_MAIN_FRAME_TIME = 10
PRED_MINMOTOR = 11


class _BitReader:
    __slots__ = ("buf", "pos", "end")

    def __init__(self, buf: bytes, pos: int = 0) -> None:
        self.buf = buf
        self.pos = pos
        self.end = len(buf)

    def remaining(self) -> int:
        return self.end - self.pos

    def read_u8(self) -> int:
        if self.pos >= self.end:
            raise EOFError("Unexpected EOF in BBL stream")
        b = self.buf[self.pos]
        self.pos += 1
        return b

    def read_u32_vb(self) -> int:
        val = 0
        shift = 0
        while True:
            b = self.read_u8()
            val |= (b & 0x7F) << shift
            if (b & 0x80) == 0:
                return val
            shift += 7
            if shift > 35:
                raise ValueError("Corrupt unsigned VB")

    def read_s32_vb(self) -> int:
        u = self.read_u32_vb()
        # ZigZag decode
        return (u >> 1) ^ -(u & 1)

    def read_neg14(self) -> int:
        u = self.read_u32_vb()
        # Sign-extend 14-bit unsigned to signed, then negate
        if u & 0x2000:
            u -= 0x4000
        return -u

    def read_tag2_3s32(self) -> Tuple[int, int, int]:
        lead = self.read_u8()
        selector = lead >> 6
        if selector == 0:
            # 3 x 2-bit signed values in remaining 6 bits
            v0 = ((lead >> 4) & 0x03)
            v1 = ((lead >> 2) & 0x03)
            v2 = (lead & 0x03)
            return (
                v0 - 4 if v0 >= 2 else v0,
                v1 - 4 if v1 >= 2 else v1,
                v2 - 4 if v2 >= 2 else v2,
            )
        if selector == 1:
            # 3 x 4-bit signed values (1st in low 4 bits of lead, 2nd/3rd in next byte)
            b1 = self.read_u8()
            v0 = lead & 0x0F
            v1 = (b1 >> 4) & 0x0F
            v2 = b1 & 0x0F
            return (
                v0 - 16 if v0 >= 8 else v0,
                v1 - 16 if v1 >= 8 else v1,
                v2 - 16 if v2 >= 8 else v2,
            )
        if selector == 2:
            # 3 x 6-bit signed values (low 6 bits of lead + 2 more bytes)
            v0 = lead & 0x3F
            v1 = self.read_u8() & 0x3F
            v2 = self.read_u8() & 0x3F
            return (
                v0 - 64 if v0 >= 32 else v0,
                v1 - 64 if v1 >= 32 else v1,
                v2 - 64 if v2 >= 32 else v2,
            )
        # selector == 3: 3 values with byte widths encoded in pairs of bits in lead
        out = [0, 0, 0]
        for i in range(3):
            size_code = (lead >> (i * 2)) & 0x03
            if size_code == 0:
                b = self.read_u8()
                out[i] = b - 256 if b >= 128 else b
            elif size_code == 1:
                b0 = self.read_u8()
                b1 = self.read_u8()
                v = b0 | (b1 << 8)
                out[i] = v - 65536 if v >= 32768 else v
            elif size_code == 2:
                b0 = self.read_u8()
                b1 = self.read_u8()
                b2 = self.read_u8()
                v = b0 | (b1 << 8) | (b2 << 16)
                out[i] = v - 16777216 if v >= 8388608 else v
            else:
                b0 = self.read_u8()
                b1 = self.read_u8()
                b2 = self.read_u8()
                b3 = self.read_u8()
                v = b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)
                out[i] = v - 4294967296 if v >= 2147483648 else v
        return out[0], out[1], out[2]

    def read_tag8_4s16(self) -> Tuple[int, int, int, int]:
        selector = self.read_u8()
        out = [0, 0, 0, 0]
        nibble_pending = False
        nibble_byte = 0
        for i in range(4):
            code = (selector >> (i * 2)) & 0x03
            if code == 0:
                out[i] = 0
            elif code == 1:
                if not nibble_pending:
                    nibble_byte = self.read_u8()
                    nib = (nibble_byte >> 4) & 0x0F
                    nibble_pending = True
                else:
                    nib = nibble_byte & 0x0F
                    nibble_pending = False
                out[i] = nib - 16 if nib >= 8 else nib
            elif code == 2:
                b = self.read_u8()
                out[i] = b - 256 if b >= 128 else b
            else:
                b0 = self.read_u8()
                b1 = self.read_u8()
                v = (b0 << 8) | b1  # big-endian in BF v2 TAG8_4S16
                out[i] = v - 65536 if v >= 32768 else v
        return out[0], out[1], out[2], out[3]

    def read_tag8_8svb(self, count: int) -> List[int]:
        if count == 1:
            return [self.read_s32_vb()]
        header = self.read_u8()
        out = [0] * count
        for i in range(count):
            if header & (1 << i):
                out[i] = self.read_s32_vb()
        return out


@dataclass
class BblLog:
    headers: Dict[str, str]
    field_names: List[str]
    data: Dict[str, np.ndarray]

    @property
    def time_s(self) -> np.ndarray:
        t = self.data["time"].astype(np.float64)
        return (t - t[0]) * 1e-6

    @property
    def motor_poles(self) -> int:
        return int(self.headers.get("motor_poles", "14"))

    @property
    def motor_output_bounds(self) -> Tuple[int, int]:
        raw = self.headers.get("motorOutput", "158,2047")
        parts = [int(x.strip()) for x in raw.split(",")]
        return parts[0], parts[1]


def _apply_predictor(
    pred: int,
    idx: int,
    current: List[int],
    prev: Optional[List[int]],
    prev2: Optional[List[int]],
    motor_idx: int,
    vbatref: int,
    min_motor: int,
) -> int:
    if pred == PRED_0:
        return 0
    if pred == PRED_PREVIOUS:
        return prev[idx] if prev is not None else 0
    if pred == PRED_STRAIGHT_LINE:
        if prev is not None and prev2 is not None:
            return 2 * prev[idx] - prev2[idx]
        return prev[idx] if prev is not None else 0
    if pred == PRED_AVERAGE_2:
        if prev is not None and prev2 is not None:
            s = prev[idx] + prev2[idx]
            return int(s / 2)  # C integer truncation toward zero
        return prev[idx] if prev is not None else 0
    if pred == PRED_MINTHROTTLE:
        return min_motor
    if pred == PRED_MOTOR_0:
        return current[motor_idx] if motor_idx >= 0 else 0
    if pred == PRED_INC:
        return (prev[idx] + 1) if prev is not None else 0
    if pred == PRED_1500:
        return 1500
    if pred == PRED_VBATREF:
        return vbatref
    if pred == PRED_MINMOTOR:
        return min_motor
    return 0


def _decode_fields(
    r: _BitReader,
    encodings: List[int],
    predictors: List[int],
    prev: Optional[List[int]],
    prev2: Optional[List[int]],
    motor_idx: int,
    vbatref: int,
    min_motor: int,
) -> List[int]:
    n = len(encodings)
    vals = [0] * n
    i = 0
    while i < n:
        enc = encodings[i]
        if enc == ENC_SIGNED_VB:
            delta = r.read_s32_vb()
            vals[i] = delta + _apply_predictor(
                predictors[i], i, vals, prev, prev2, motor_idx, vbatref, min_motor
            )
            i += 1
        elif enc == ENC_UNSIGNED_VB:
            delta = r.read_u32_vb()
            vals[i] = delta + _apply_predictor(
                predictors[i], i, vals, prev, prev2, motor_idx, vbatref, min_motor
            )
            i += 1
        elif enc == ENC_NEG_14BIT:
            delta = r.read_neg14()
            vals[i] = delta + _apply_predictor(
                predictors[i], i, vals, prev, prev2, motor_idx, vbatref, min_motor
            )
            i += 1
        elif enc == ENC_NULL:
            vals[i] = _apply_predictor(
                predictors[i], i, vals, prev, prev2, motor_idx, vbatref, min_motor
            )
            i += 1
        elif enc == ENC_TAG2_3S32:
            d0, d1, d2 = r.read_tag2_3s32()
            for k, d in enumerate((d0, d1, d2)):
                if i + k < n:
                    vals[i + k] = d + _apply_predictor(
                        predictors[i + k], i + k, vals, prev, prev2, motor_idx, vbatref, min_motor
                    )
            i += 3
        elif enc == ENC_TAG8_4S16:
            d0, d1, d2, d3 = r.read_tag8_4s16()
            for k, d in enumerate((d0, d1, d2, d3)):
                if i + k < n:
                    vals[i + k] = d + _apply_predictor(
                        predictors[i + k], i + k, vals, prev, prev2, motor_idx, vbatref, min_motor
                    )
            i += 4
        elif enc == ENC_TAG8_8SVB:
            count = 1
            while count < 8 and (i + count) < n and encodings[i + count] == ENC_TAG8_8SVB:
                count += 1
            deltas = r.read_tag8_8svb(count)
            for k, d in enumerate(deltas):
                vals[i + k] = d + _apply_predictor(
                    predictors[i + k], i + k, vals, prev, prev2, motor_idx, vbatref, min_motor
                )
            i += count
        else:
            raise ValueError(f"Unsupported BBL encoding {enc} at field {i}")
    return vals


def decode_bbl(path: str | Path, log_index: int = 0) -> BblLog:
    """Decode a Betaflight Blackbox v2 binary .bbl file."""
    raw = Path(path).read_bytes()
    marker = b"H Product:Blackbox flight data recorder by Nicholas Sherlock\n"
    starts: List[int] = []
    pos = 0
    while True:
        idx = raw.find(marker, pos)
        if idx < 0:
            break
        starts.append(idx)
        pos = idx + len(marker)
    if not starts:
        raise ValueError(f"No Blackbox v2 header found in {path}")
    if log_index >= len(starts):
        raise IndexError(f"Requested log_index={log_index}, but only {len(starts)} logs exist")

    seg_start = starts[log_index]
    seg_end = starts[log_index + 1] if (log_index + 1) < len(starts) else len(raw)
    seg = raw[seg_start:seg_end]

    # Parse ASCII header lines ("H key:value\n")
    headers: Dict[str, str] = {}
    p = 0
    while p < len(seg) and seg[p : p + 2] == b"H ":
        nl = seg.find(b"\n", p)
        if nl < 0:
            break
        line = seg[p + 2 : nl].decode("ascii", errors="replace").strip()
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip()] = v.strip()
        p = nl + 1

    field_names = [s.strip() for s in headers["Field I name"].split(",")]
    i_pred = [int(x) for x in headers["Field I predictor"].split(",")]
    i_enc = [int(x) for x in headers["Field I encoding"].split(",")]
    p_pred = [int(x) for x in headers["Field P predictor"].split(",")]
    p_enc = [int(x) for x in headers["Field P encoding"].split(",")]

    s_enc = [int(x) for x in headers["Field S encoding"].split(",")] if "Field S encoding" in headers else []
    s_pred = [int(x) for x in headers["Field S predictor"].split(",")] if "Field S predictor" in headers else []

    motor_idx = field_names.index("motor[0]") if "motor[0]" in field_names else -1
    vbatref = int(headers.get("vbatref", "0"))
    min_motor = int(headers.get("motorOutput", "158,2047").split(",")[0])

    r = _BitReader(seg, p)
    rows: List[List[int]] = []
    prev: Optional[List[int]] = None
    prev2: Optional[List[int]] = None
    prev_s: Optional[List[int]] = None

    while r.remaining() > 0:
        ftype = r.read_u8()
        if ftype == ord("I"):
            try:
                cur = _decode_fields(r, i_enc, i_pred, prev, prev2, motor_idx, vbatref, min_motor)
            except (EOFError, ValueError):
                break
            rows.append(cur)
            prev2 = cur
            prev = cur
        elif ftype == ord("P"):
            if prev is None:
                continue
            try:
                cur = _decode_fields(r, p_enc, p_pred, prev, prev2, motor_idx, vbatref, min_motor)
            except (EOFError, ValueError):
                break
            rows.append(cur)
            prev2 = prev
            prev = cur
        elif ftype == ord("S"):
            if not s_enc:
                break
            try:
                prev_s = _decode_fields(r, s_enc, s_pred, prev_s, None, -1, vbatref, min_motor)
            except (EOFError, ValueError):
                break
        elif ftype == ord("E"):
            if r.remaining() < 1:
                break
            ev = r.read_u8()
            if ev == 0xFF:
                # End of log ("End of log\0")
                break
            elif ev == 0x00:  # SYNC_BEEP
                r.read_u32_vb()
            elif ev == 0x0D:  # FLIGHT_MODE
                r.read_u32_vb()
                r.read_u32_vb()
            elif ev == 0x0E:  # LOGGING_RESUME
                r.read_u32_vb()
                r.read_u32_vb()
            elif ev == 0x14:  # DISARM
                r.read_u32_vb()
            elif ev == 0x0C:  # INFLIGHT_ADJUSTMENT
                b = r.read_u8()
                if b & 0x80:
                    r.pos += 4
                else:
                    r.read_s32_vb()
            elif ev == 0x0A:  # AUTOTUNE_CYCLE_START
                r.pos += 3
            elif ev == 0x0B:  # AUTOTUNE_TARGETS
                r.pos += 6
            else:
                # Unknown event, try to resync on next I frame
                pass
        else:
            # Skip padding / unknown byte until next valid frame
            continue

    arr = np.asarray(rows, dtype=np.int64)
    if arr.ndim != 2 or arr.shape[0] == 0:
        raise ValueError(f"Decoded 0 main frames from {path}")

    data = {name: arr[:, idx] for idx, name in enumerate(field_names)}
    return BblLog(headers=headers, field_names=field_names, data=data)


@dataclass
class ThrustStandTrace:
    time_s: np.ndarray
    throttle: np.ndarray        # normalized [0, 1]
    rpm: np.ndarray             # mechanical RPM
    thrust_n: np.ndarray        # Newtons (tared)
    vbat_v: np.ndarray          # Volts
    ibat_a: np.ndarray          # Battery current (A, minus FC quiescent current)
    ibat_raw_a: np.ndarray      # Raw logged battery current (A)
    gyro_unfilt: np.ndarray     # shape (N, 3) deg/s
    active_motor_idx: int
    fc_quiescent_a: float
    tare_offset_n: float
    coastdown_drift_n: float
    headers: Dict[str, str]


def extract_thrust_stand_trace(bbl: BblLog) -> ThrustStandTrace:
    """Convert raw BBL channels into calibrated SI thrust-stand signals."""
    time_s = bbl.time_s

    # Auto-detect active motor channel
    motor_spans = []
    for m in range(4):
        key = f"motor[{m}]"
        if key in bbl.data:
            v = bbl.data[key]
            motor_spans.append((int(v.max() - v.min()), m))
    motor_spans.sort(reverse=True)
    active_m = motor_spans[0][1]

    raw_motor = bbl.data[f"motor[{active_m}]"].astype(np.float64)
    min_motor, max_motor = bbl.motor_output_bounds
    # When motor[0] is off during single-motor thrust-stand tests, PRED_MINMOTOR
    # shifts decoded motor[0..3] up by +min_motor (e.g. 0 -> 158, 2047 -> 2205).
    if raw_motor.max() > max_motor + 10:
        raw_motor = raw_motor - float(min_motor)
    # DShot throttle: 0 = disarmed/off, 48..2047 = 0..100%
    throttle = np.where(raw_motor <= 48.0, 0.0, (raw_motor - 48.0) / 1999.0)
    throttle = np.clip(throttle, 0.0, 1.0)

    # eRPM -> mechanical RPM
    # Betaflight blackbox logs eRPM in units of 100 eRPM (i.e. eRPM_value * 100 = electrical RPM)
    erpm_key = f"eRPM[{active_m}]"
    if erpm_key in bbl.data:
        poles = max(bbl.motor_poles, 2)
        rpm = bbl.data[erpm_key].astype(np.float64) * 100.0 / (poles / 2.0)
    else:
        rpm = np.zeros_like(time_s)

    # Thrust: thrustStandGetThrustCg() logs centigrams (0.01 gf)
    thrust_raw_n = bbl.data["thrust"].astype(np.float64) * 0.01 * 9.80665e-3

    # Voltage & current: Betaflight logs vbatLatest in 0.01 V, amperageLatest in 0.01 A
    vbat_v = bbl.data["vbatLatest"].astype(np.float64) * 0.01
    ibat_raw_a = bbl.data["amperageLatest"].astype(np.float64) * 0.01

    # Pre-roll zero-throttle mask for tare and quiescent current
    zero_start = np.where(throttle > 0.02)[0]
    preroll_end = int(zero_start[0]) if len(zero_start) > 0 else min(200, len(time_s))
    if preroll_end > 20:
        tare_n = float(np.median(thrust_raw_n[: preroll_end - 10]))
        fc_a = float(np.median(ibat_raw_a[: preroll_end - 10]))
    else:
        tare_n = 0.0
        fc_a = 0.0

    thrust_n = thrust_raw_n - tare_n
    ibat_a = np.maximum(0.0, ibat_raw_a - fc_a)

    # Coast-down tare drift check (last 300 ms if throttle is 0)
    tail_mask = (time_s > (time_s[-1] - 0.35)) & (throttle < 0.01) & (rpm < 200.0)
    drift_n = float(np.median(thrust_n[tail_mask])) if np.sum(tail_mask) > 20 else 0.0

    # Unfiltered gyro (deg/s)
    gyro = np.zeros((len(time_s), 3), dtype=np.float64)
    for ax in range(3):
        k = f"gyroUnfilt[{ax}]"
        if k in bbl.data:
            gyro[:, ax] = bbl.data[k].astype(np.float64)

    return ThrustStandTrace(
        time_s=time_s,
        throttle=throttle,
        rpm=rpm,
        thrust_n=thrust_n,
        vbat_v=vbat_v,
        ibat_a=ibat_a,
        ibat_raw_a=ibat_raw_a,
        gyro_unfilt=gyro,
        active_motor_idx=active_m,
        fc_quiescent_a=fc_a,
        tare_offset_n=tare_n,
        coastdown_drift_n=drift_n,
        headers=bbl.headers,
    )


@dataclass
class SysIdSegments:
    active_start_s: float
    plateaus: List[Tuple[float, float]]   # (start_s, end_s) of settled second half of each plateau
    phase2_window: Tuple[float, float]    # (start_s, end_s) of idle<->peak step pairs
    phase3_window: Tuple[float, float]    # (start_s, end_s) of mid-throttle log-chirp
    step_up_times: List[float]
    step_down_times: List[float]


def segment_sysid_trace(
    trace: ThrustStandTrace,
    plateau_dwell_s: float = 0.8,
    step_pairs: int = 2,
    chirp_duration_s: float = 3.5,
) -> SysIdSegments:
    """Locate the canonical SYS_ID phases relative to active waveform start."""
    t = trace.time_s
    u = trace.throttle

    nz = np.where(u > 0.05)[0]
    if len(nz) == 0:
        raise ValueError("No active throttle segment found in trace")
    t0 = float(t[nz[0]])

    plateaus: List[Tuple[float, float]] = []
    for k in range(6):
        p_start = t0 + k * plateau_dwell_s
        # Settled second half of each plateau (avoiding leading transient and trailing edge)
        plateaus.append((p_start + 0.45 * plateau_dwell_s, p_start + 0.95 * plateau_dwell_s))

    p1_end = t0 + 6.0 * plateau_dwell_s
    p2_start = p1_end
    p2_end = p2_start + 0.5 + step_pairs * 0.9
    p3_start = p2_end
    p3_end = p3_start + chirp_duration_s

    step_up_times = [p2_start + 0.5 + k * 0.9 for k in range(step_pairs)]
    step_down_times = [p2_start + 0.5 + k * 0.9 + 0.4 for k in range(step_pairs)]

    return SysIdSegments(
        active_start_s=t0,
        plateaus=plateaus,
        phase2_window=(p2_start, p2_end),
        phase3_window=(p3_start, p3_end),
        step_up_times=step_up_times,
        step_down_times=step_down_times,
    )


def load_tuner_csv(path: str | Path) -> Dict[str, np.ndarray]:
    """Load a Pr0Drone tuner_*.csv (supports both '.' and ',' decimal locales)."""
    lines = Path(path).read_text(encoding="utf-8").splitlines()
    header = [h.strip() for h in lines[0].split(",")]
    n_cols = len(header)
    rows: List[List[float]] = []

    for line in lines[1:]:
        line = line.strip()
        if not line:
            continue
        parts = line.split(",")
        if len(parts) == n_cols:
            rows.append([float(x) for x in parts])
        elif len(parts) == 2 * n_cols:
            # European decimal comma inside comma-delimited CSV: pair adjacent tokens
            rows.append([float(f"{parts[2 * i]}.{parts[2 * i + 1]}") for i in range(n_cols)])
        else:
            continue

    arr = np.asarray(rows, dtype=np.float64)
    return {name: arr[:, i] for i, name in enumerate(header)}
