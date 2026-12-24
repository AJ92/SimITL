#!/usr/bin/env python3
"""
Closed-loop autopilot regression test for libSimITL.

Verifies virtual barometer, virtual GPS, real Mahony IMU (without compass),
Altitude Hold, Position Hold, and Return to Home (GPS Rescue) against the
compiled SimITL library with full 6-DOF rigid-body integration.

Coordinate system (SimITL left-handed Y-Up, matches Unity):
  - World: +X = East (m), +Y = Up (m), +Z = North (m)
  - Body:  +X = Right (m), +Y = Up (m), +Z = Forward (m)
  - Angular velocity (rad/s, left-hand rule):
      +X = pitch nose down, +Y = yaw CW, +Z = roll left wing down
  - StateInit.quadInvInertia.y is negative (-abs(invInertiaY))

Usage:
  python tools/replicator/test_autopilot.py
  python tools/replicator/test_autopilot.py --lib path/to/libSimITL.dll
"""

from __future__ import annotations

import argparse
import base64
import ctypes
import math
import os
import pathlib
import platform
import socket
import struct
import sys
import tempfile
import time

from test_rotor_aero import (
    GpsData,
    StateInit,
    StateInput,
    StateOutput,
    Vec3F,
    Vec4F,
    default_repo_root,
    load_simitl,
    quat_to_mat3,
)


# ---------------------------------------------------------------------------
# Minimal stdlib WebSocket client for Betaflight UART1 CLI (ws://127.0.0.1:5761)
# ---------------------------------------------------------------------------


class BetaflightWsCli:
    """Minimal RFC 6455 binary WebSocket client for SimITL UART1 CLI."""

    def __init__(self, host: str = "127.0.0.1", port: int = 5761) -> None:
        self.host = host
        self.port = port
        self.sock: socket.socket | None = None
        self._rx_buf = bytearray()

    def connect(self, timeout_s: float = 5.0) -> None:
        deadline = time.monotonic() + timeout_s
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            try:
                sock = socket.create_connection((self.host, self.port), timeout=1.0)
                key = base64.b64encode(os.urandom(16)).decode("ascii")
                req = (
                    f"GET / HTTP/1.1\r\n"
                    f"Host: {self.host}:{self.port}\r\n"
                    f"Upgrade: websocket\r\n"
                    f"Connection: Upgrade\r\n"
                    f"Sec-WebSocket-Key: {key}\r\n"
                    f"Sec-WebSocket-Version: 13\r\n"
                    f"Sec-WebSocket-Protocol: binary\r\n"
                    f"\r\n"
                )
                sock.sendall(req.encode("ascii"))
                resp = b""
                while b"\r\n\r\n" not in resp:
                    chunk = sock.recv(4096)
                    if not chunk:
                        raise ConnectionError("WebSocket handshake closed early")
                    resp += chunk
                if b"101" not in resp.split(b"\r\n", 1)[0]:
                    raise ConnectionError(f"Unexpected WebSocket response: {resp!r}")
                sock.setblocking(False)
                self.sock = sock
                return
            except OSError as err:
                last_err = err
                time.sleep(0.05)
        raise ConnectionError(f"Failed to connect to ws://{self.host}:{self.port}: {last_err}")

    def send_binary(self, payload: bytes) -> None:
        assert self.sock is not None
        mask = os.urandom(4)
        length = len(payload)
        header = bytearray([0x82])  # FIN + binary opcode
        if length < 126:
            header.append(0x80 | length)
        elif length < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack("!H", length))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack("!Q", length))
        header.extend(mask)
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        self.sock.sendall(bytes(header) + masked)

    def recv_available(self) -> bytes:
        assert self.sock is not None
        while True:
            try:
                chunk = self.sock.recv(8192)
                if not chunk:
                    break
                self._rx_buf.extend(chunk)
            except BlockingIOError:
                break
            except OSError:
                break

        out = bytearray()
        while len(self._rx_buf) >= 2:
            b0 = self._rx_buf[0]
            b1 = self._rx_buf[1]
            opcode = b0 & 0x0F
            masked = (b1 & 0x80) != 0
            length = b1 & 0x7F
            idx = 2
            if length == 126:
                if len(self._rx_buf) < 4:
                    break
                length = struct.unpack("!H", self._rx_buf[2:4])[0]
                idx = 4
            elif length == 127:
                if len(self._rx_buf) < 10:
                    break
                length = struct.unpack("!Q", self._rx_buf[2:10])[0]
                idx = 10
            mask_len = 4 if masked else 0
            if len(self._rx_buf) < idx + mask_len + length:
                break
            payload = bytes(self._rx_buf[idx + mask_len : idx + mask_len + length])
            if masked:
                mask = self._rx_buf[idx : idx + 4]
                payload = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
            del self._rx_buf[: idx + mask_len + length]
            if opcode in (1, 2):
                out.extend(payload)
        return bytes(out)

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


# ---------------------------------------------------------------------------
# Quad model and 6-DOF closed-loop simulation harness
# ---------------------------------------------------------------------------


def make_quad_init(eeprom_path: bytes) -> StateInit:
    """Create a 5-inch 6S quad configuration with left-handed negative Y inertia."""
    s = StateInit()
    for i in range(4):
        s.motorKV[i] = 1950.0
        s.motorR[i] = 0.085
        s.motorI0[i] = 0.15
    s.motorRth = 0.25
    s.motorCth = 30.0
    s.motorMaxT = 128.0
    s.propBladeCount = 3
    s.propDiameter = 5.1
    s.propMaxRpm = 34900.0
    s.propAFactor = 1.98e-8
    s.propTorqueFactor = 0.0085
    s.propInertia = 3.8e-6
    s.propThrustFactor = Vec3F(-0.003321, -0.2485, 27.661)
    s.propHarmonic1Amp = 0.04
    s.propHarmonic2Amp = 0.06
    s.frameDragArea = Vec3F(0.012, 0.028, 0.012)
    s.frameDragConstant = 1.15
    s.quadMass = 0.620
    # Negative Y inverse inertia matches the SimITL left-handed yaw reaction sign.
    s.quadInvInertia = Vec3F(450.0, -300.0, 450.0)
    s.batInternalR = 0.018
    s.quadBatCellCount = 6
    s.quadBatCapacityCharged = 1300.0
    s.quadBatCapacity = 1300.0
    # Betaflight Quad-X motor positions in SimITL body frame (X=Right, Y=Up, Z=Forward).
    s.quadMotorPos[0] = Vec3F(0.0672, 0.005, -0.0672)   # M1: Rear Right
    s.quadMotorPos[1] = Vec3F(0.0672, 0.005, 0.0672)    # M2: Front Right
    s.quadMotorPos[2] = Vec3F(-0.0672, 0.005, -0.0672)  # M3: Rear Left
    s.quadMotorPos[3] = Vec3F(-0.0672, 0.005, 0.0672)   # M4: Front Left
    s.quadMotorDir[0] = -1.0
    s.quadMotorDir[1] = 1.0
    s.quadMotorDir[2] = 1.0
    s.quadMotorDir[3] = -1.0
    s.minPropWashSpeed = 1.0
    s.maxPropWashSpeed = 14.0
    s.propWashAngleOfAttack = 0.5
    s.propWashFactor = 0.35
    s.ambientTemp = 22.0
    s.gps = GpsData(484208769, 107112636, 50000)  # 500 m MSL origin
    for i, b in enumerate(eeprom_path[:511]):
        s.eepromName[i] = b
    return s


class SimHarness:
    """Drives libSimITL in closed-loop 6-DOF flight with a flat ground plane at y = 0."""

    def __init__(self, lib: ctypes.CDLL, dt: float = 0.002) -> None:
        self.lib = lib
        self.dt = dt
        self.inp = StateInput()
        self.inp.delta = dt
        for i in range(8):
            self.inp.rcData[i] = -1.0
        self.inp.rcData[0] = 0.0  # Roll centered
        self.inp.rcData[1] = 0.0  # Pitch centered
        self.inp.rcData[2] = -1.0  # Throttle low
        self.inp.rcData[3] = 0.0  # Yaw centered
        self.inp.rotation[0] = Vec3F(1.0, 0.0, 0.0)
        self.inp.rotation[1] = Vec3F(0.0, 1.0, 0.0)
        self.inp.rotation[2] = Vec3F(0.0, 0.0, 1.0)
        self.inp.position = Vec3F(0.0, 0.0, 0.0)
        self.inp.vbat = 25.2
        self.inp.contact = 1
        self.inp.openLoop = 0
        self.out = StateOutput()

    def set_rc(
        self,
        roll: float = 0.0,
        pitch: float = 0.0,
        throttle: float = -1.0,
        yaw: float = 0.0,
        aux1: float = -1.0,
        aux2: float = -1.0,
        aux3: float = -1.0,
        aux4: float = -1.0,
    ) -> None:
        self.inp.rcData[0] = roll
        self.inp.rcData[1] = pitch
        self.inp.rcData[2] = throttle
        self.inp.rcData[3] = yaw
        self.inp.rcData[4] = aux1
        self.inp.rcData[5] = aux2
        self.inp.rcData[6] = aux3
        self.inp.rcData[7] = aux4

    def step(self, n_steps: int, ground_plane: bool = True) -> StateOutput:
        for _ in range(n_steps):
            self.lib.simitl_update(ctypes.byref(self.inp))
            out = self.lib.simitl_get_state()
            self.out = out

            vx = out.linearVelocity.x
            vy = out.linearVelocity.y
            vz = out.linearVelocity.z

            nx = self.inp.position.x + vx * self.dt
            ny = self.inp.position.y + vy * self.dt
            nz = self.inp.position.z + vz * self.dt

            if ground_plane and ny <= 0.0:
                ny = 0.0
                if vy < 0.0:
                    vy = 0.0
                vx *= 0.85
                vz *= 0.85
                self.inp.contact = 1
                self.inp.rotation[0] = Vec3F(1.0, 0.0, 0.0)
                self.inp.rotation[1] = Vec3F(0.0, 1.0, 0.0)
                self.inp.rotation[2] = Vec3F(0.0, 0.0, 1.0)
                self.inp.angularVelocity = Vec3F(0.0, 0.0, 0.0)
            else:
                self.inp.contact = 0
                m = quat_to_mat3(out.orientation)
                self.inp.rotation[0], self.inp.rotation[1], self.inp.rotation[2] = m[0], m[1], m[2]
                self.inp.angularVelocity = out.angularVelocity

            self.inp.position = Vec3F(nx, ny, nz)
            self.inp.linearVelocity = Vec3F(vx, vy, vz)
        return self.out

    def avg_rpm(self) -> float:
        return sum(abs(self.out.motorRpm[i]) for i in range(4)) * 0.25

    def horiz_dist_home(self) -> float:
        return math.hypot(self.inp.position.x, self.inp.position.z)

    def horiz_speed(self) -> float:
        return math.hypot(self.inp.linearVelocity.x, self.inp.linearVelocity.z)


def send_cli_command(cli: BetaflightWsCli, harness: SimHarness, cmd: str, wait_ms: int = 80) -> str:
    """Send one Betaflight CLI command while stepping the simulator so TASK_SERIAL services it."""
    cli.send_binary((cmd + "\r\n").encode("ascii"))
    reply = bytearray()
    steps = max(1, wait_ms // 10)
    for _ in range(steps):
        # Advance sim time so TASK_SERIAL runs and wsUpdateThread flushes WebSocket buffers.
        harness.step(int(0.010 / harness.dt), ground_plane=True)
        time.sleep(0.012)
        reply.extend(cli.recv_available())
    return reply.decode("ascii", errors="ignore")


def configure_autopilot_eeprom(harness: SimHarness) -> str:
    """Configure AUX switches and rescue parameters via UART1 WebSocket CLI, then save and reboot."""
    cli = BetaflightWsCli()
    cli.connect(timeout_s=5.0)
    try:
        # Allow wsUpdateThread to finish LWS_CALLBACK_ESTABLISHED before sending CLI input.
        time.sleep(0.10)
        cli.send_binary(b"#\r\n")
        cli_ready = False
        buf = bytearray()
        for _ in range(50):
            harness.step(int(0.010 / harness.dt), ground_plane=True)
            time.sleep(0.020)
            buf.extend(cli.recv_available())
            if b"Entering CLI Mode" in buf or b"\r\n# " in buf:
                cli_ready = True
                break
        if not cli_ready:
            raise RuntimeError(f"Betaflight CLI prompt did not appear (rx={bytes(buf)!r})")

        status_text = send_cli_command(cli, harness, "status", wait_ms=200)

        commands = [
            # AUX1 (ch 0): ARM (permanentId 0)
            "aux 0 0 0 1700 2100 0 0",
            # AUX2 (ch 1) mid: ANGLE (permanentId 1), high: ALTHOLD (permanentId 3)
            "aux 1 1 1 1300 1700 0 0",
            "aux 2 3 1 1700 2100 0 0",
            # AUX3 (ch 2) high: POS HOLD (permanentId 11)
            "aux 3 11 2 1700 2100 0 0",
            # AUX4 (ch 3) high: GPS RESCUE (permanentId 46)
            "aux 4 46 3 1700 2100 0 0",
            # Match pr0p quad configs: negative quadInvInertia.y corresponds to props-out.
            "set yaw_motors_reversed = ON",
            # Configure rescue and autopilot settings for a 5-inch 6S quad (~1140 us hover)
            "set gps_rescue_min_start_dist = 15",
            "set gps_rescue_alt_mode = FIXED_ALT",
            "set gps_rescue_return_alt = 15",
            "set gps_rescue_ground_speed = 700",
            "set gps_rescue_ascend_rate = 350",
            "set gps_rescue_descend_rate = 150",
            "set gps_rescue_allow_arming_without_fix = OFF",
            "set ap_hover_throttle = 1140",
            "set ap_throttle_min = 1050",
            "set small_angle = 180",
        ]
        for cmd in commands:
            send_cli_command(cli, harness, cmd, wait_ms=50)

        # Save triggers a soft reboot inside bf_bridge_step()
        send_cli_command(cli, harness, "save", wait_ms=200)
        return status_text
    finally:
        cli.close()


# ---------------------------------------------------------------------------
# End-to-end closed-loop autopilot tests
# ---------------------------------------------------------------------------


def run_tests(lib: ctypes.CDLL) -> bool:
    failures: list[str] = []

    def check(cond: bool, msg: str) -> None:
        status = "PASS" if cond else "FAIL"
        print(f"  [{status}] {msg}")
        if not cond:
            failures.append(msg)

    with tempfile.TemporaryDirectory(prefix="simitl_autopilot_test_", ignore_cleanup_errors=True) as tmpdir:
        eeprom_path = pathlib.Path(tmpdir) / "autopilot_eeprom.bin"
        init = make_quad_init(str(eeprom_path).encode("ascii"))
        lib.simitl_init(ctypes.byref(init))

        harness = SimHarness(lib, dt=0.002)
        # Allow boot grace time, gyro calibration, and initial virtual GPS/baro ticks
        harness.step(int(3.0 / harness.dt), ground_plane=True)

        print("=== TEST 0: CLI Sensor Detection & EEPROM Setup ===")
        status_text = configure_autopilot_eeprom(harness)
        print("  CLI status excerpt:")
        for line in status_text.splitlines():
            if any(k in line for k in ("System", "GYRO", "BARO", "GPS", "Arming")):
                print(f"    {line.strip()}")

        check("BARO" in status_text, "Virtual barometer detected in Betaflight CLI status")
        check("GPS" in status_text, "Virtual GPS detected in Betaflight CLI status")

        # Wait 6.0 s after soft reboot for gyro calibration, baro samples, and GPS fix
        harness.set_rc(throttle=-1.0, aux1=-1.0)
        harness.step(int(6.0 / harness.dt), ground_plane=True)

        # Arm on ground with AUX1 high and throttle low
        harness.set_rc(throttle=-1.0, aux1=1.0, aux2=0.0)  # ARM + ANGLE
        harness.step(int(0.4 / harness.dt), ground_plane=True)
        arm_rpm = harness.avg_rpm()
        check(arm_rpm > 1000.0, f"Quad armed with GPS home fix (avgRPM={arm_rpm:.0f} > 1000)")

        # ------------------------------------------------------------------
        # TEST 1: Altitude Hold (Baro + Z Kalman + Real Mahony IMU)
        # ------------------------------------------------------------------
        print("\n=== TEST 1: Altitude Hold ===")
        # Climb manually in ANGLE mode until altitude exceeds 10 m
        harness.set_rc(throttle=-0.35, aux1=1.0, aux2=0.0)
        for _ in range(int(6.0 / harness.dt)):
            harness.step(1, ground_plane=True)
            if harness.inp.position.y >= 10.0:
                break

        alt_at_engage = harness.inp.position.y
        print(f"  Engaging ALT_HOLD at y={alt_at_engage:.2f} m, vy={harness.inp.linearVelocity.y:+.2f} m/s")
        check(alt_at_engage >= 8.0, f"Reached climb altitude before ALT_HOLD ({alt_at_engage:.2f} m >= 8.0 m)")

        # Engage ALT_HOLD (AUX2 high) with throttle centered in hover deadband.
        # rcCommand[THROTTLE] maps [mincheck=1050, 2000] to [0, 1], while
        # rcUsToThrottle(1140) = 0.14; 1185 us (-0.63) lands inside the deadband.
        harness.set_rc(throttle=-0.63, aux1=1.0, aux2=1.0)
        harness.step(int(6.0 / harness.dt), ground_plane=True)
        alt_settled = harness.inp.position.y
        vy_settled = harness.inp.linearVelocity.y
        print(f"  After 6s ALT_HOLD: y={alt_settled:.2f} m, vy={vy_settled:+.2f} m/s")

        # Hold for another 4s and measure drift
        alt_samples: list[float] = []
        for _ in range(40):
            harness.step(int(0.1 / harness.dt), ground_plane=True)
            alt_samples.append(harness.inp.position.y)
        alt_span = max(alt_samples) - min(alt_samples)
        alt_mean = sum(alt_samples) / len(alt_samples)
        print(f"  4s steady window: mean={alt_mean:.2f} m, span={alt_span:.2f} m, vy={harness.inp.linearVelocity.y:+.2f} m/s")
        check(
            alt_mean > 6.0 and alt_span < 1.5,
            f"ALT_HOLD holds altitude steadily (mean={alt_mean:.2f} m, span={alt_span:.2f} m < 1.5 m)",
        )
        check(
            abs(harness.inp.linearVelocity.y) < 0.8,
            f"ALT_HOLD vertical velocity settled (|vy|={abs(harness.inp.linearVelocity.y):.2f} m/s < 0.8 m/s)",
        )

        # ------------------------------------------------------------------
        # TEST 2: Compassless GPS Heading Lock & Position Hold
        # ------------------------------------------------------------------
        print("\n=== TEST 2: Compassless GPS Heading Lock & Position Hold ===")
        # Pitch forward (+0.55) in ALT_HOLD + ANGLE for 5.0 s to fly straight North
        # (>5 m/s, >15 deg pitch) so Mahony IMU locks heading from GPS CoG without a compass.
        harness.set_rc(roll=0.0, pitch=0.55, throttle=-0.63, yaw=0.0, aux1=1.0, aux2=1.0)
        harness.step(int(5.0 / harness.dt), ground_plane=True)
        pos_before_ph = (harness.inp.position.x, harness.inp.position.y, harness.inp.position.z)
        spd_before_ph = harness.horiz_speed()
        print(
            f"  After forward flight: pos=({pos_before_ph[0]:.1f}, {pos_before_ph[1]:.1f}, {pos_before_ph[2]:.1f}) m, "
            f"v_xy={spd_before_ph:.2f} m/s"
        )
        check(
            spd_before_ph > 5.0 and pos_before_ph[2] > 20.0,
            f"Forward flight built speed for GPS CoG heading lock (v_xy={spd_before_ph:.2f} m/s, z={pos_before_ph[2]:.1f} m)",
        )

        # Engage POS_HOLD (AUX3 high) + ALT_HOLD (AUX2 high), sticks centered
        harness.set_rc(roll=0.0, pitch=0.0, throttle=-0.63, yaw=0.0, aux1=1.0, aux2=1.0, aux3=1.0)
        harness.step(int(6.0 / harness.dt), ground_plane=True)
        anchor_x = harness.inp.position.x
        anchor_z = harness.inp.position.z
        spd_after_brake = harness.horiz_speed()
        print(
            f"  After 6s POS_HOLD braking: pos=({anchor_x:.2f}, {harness.inp.position.y:.2f}, {anchor_z:.2f}) m, "
            f"v_xy={spd_after_brake:.2f} m/s"
        )

        # Observe 4s of settled hold
        max_drift = 0.0
        for _ in range(40):
            harness.step(int(0.1 / harness.dt), ground_plane=True)
            d = math.hypot(harness.inp.position.x - anchor_x, harness.inp.position.z - anchor_z)
            max_drift = max(max_drift, d)
        print(
            f"  After 4s settled POS_HOLD: pos=({harness.inp.position.x:.2f}, {harness.inp.position.y:.2f}, "
            f"{harness.inp.position.z:.2f}) m, max_drift={max_drift:.2f} m, v_xy={harness.horiz_speed():.2f} m/s"
        )
        check(
            spd_after_brake < 1.5 and harness.horiz_speed() < 0.8,
            f"POS_HOLD arrested horizontal speed (v_xy={harness.horiz_speed():.2f} m/s < 0.8 m/s)",
        )
        check(
            max_drift < 3.0,
            f"POS_HOLD held horizontal position (max_drift={max_drift:.2f} m < 3.0 m)",
        )

        # ------------------------------------------------------------------
        # TEST 3: Return to Home (GPS Rescue)
        # ------------------------------------------------------------------
        print("\n=== TEST 3: Return to Home (GPS Rescue) ===")
        dist_start = harness.horiz_dist_home()
        print(
            f"  Triggering GPS_RESCUE at pos=({harness.inp.position.x:.1f}, {harness.inp.position.y:.1f}, "
            f"{harness.inp.position.z:.1f}) m (dist_home={dist_start:.1f} m)"
        )
        check(dist_start > 25.0, f"Starting RTH well away from home (dist={dist_start:.1f} m > 25 m)")

        # Flip GPS_RESCUE ON (AUX4 high), turn off manual ALT_HOLD/POS_HOLD switches
        harness.set_rc(roll=0.0, pitch=0.0, throttle=-0.63, yaw=0.0, aux1=1.0, aux2=-1.0, aux3=-1.0, aux4=1.0)

        min_dist_home = dist_start
        max_alt_rth = harness.inp.position.y
        landed = False
        disarmed_at_home = False

        for sec in range(1, 51):
            harness.step(int(1.0 / harness.dt), ground_plane=True)
            dist_now = harness.horiz_dist_home()
            alt_now = harness.inp.position.y
            rpm_now = harness.avg_rpm()
            min_dist_home = min(min_dist_home, dist_now)
            max_alt_rth = max(max_alt_rth, alt_now)
            if sec % 5 == 0 or (dist_now < 5.0 and alt_now < 2.0):
                print(
                    f"  t={sec:2d}s | pos=({harness.inp.position.x:+5.1f}, {alt_now:5.1f}, "
                    f"{harness.inp.position.z:+5.1f}) m | dist_home={dist_now:5.1f} m | "
                    f"v_xy={harness.horiz_speed():4.1f} m/s | avgRPM={rpm_now:5.0f}"
                )
            if dist_now < 5.0 and alt_now <= 0.15 and rpm_now < 200.0:
                landed = True
                disarmed_at_home = True
                break

        print(
            f"  RTH summary: max_alt={max_alt_rth:.1f} m, min_dist_home={min_dist_home:.2f} m, "
            f"final_pos=({harness.inp.position.x:.2f}, {harness.inp.position.y:.2f}, {harness.inp.position.z:.2f}) m, "
            f"disarmed={disarmed_at_home}"
        )
        check(
            max_alt_rth >= 13.5,
            f"RTH climbed to return altitude (~15 m fixed, reached {max_alt_rth:.1f} m)",
        )
        check(
            min_dist_home < 5.0,
            f"RTH navigated back to home (min_dist_home={min_dist_home:.2f} m < 5.0 m)",
        )
        check(
            landed and disarmed_at_home,
            f"RTH descended and disarmed at home (y={harness.inp.position.y:.2f} m, avgRPM={harness.avg_rpm():.0f})",
        )

    print("\n" + ("ALL AUTOPILOT CHECKS PASSED" if not failures else f"FAILED ({len(failures)} check(s))"))
    return len(failures) == 0


def main() -> None:
    repo = default_repo_root()
    is_win = platform.system() == "Windows"
    default_lib = (
        repo / "build" / "win" / "install" / "bin" / "libSimITL.dll"
        if is_win
        else repo / "build" / "linux" / "install" / "lib" / "simitl" / "libSimITL.so"
    )

    parser = argparse.ArgumentParser(description="Verify SimITL Baro, Alt Hold, Pos Hold, and RTH.")
    parser.add_argument("--lib", type=pathlib.Path, default=default_lib, help="Path to libSimITL.dll / libSimITL.so")
    args = parser.parse_args()

    lib = load_simitl(args.lib)
    ok = run_tests(lib)
    sys.stdout.flush()
    exit_code = 0 if ok else 1
    if platform.system() == "Windows":
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.TerminateProcess.argtypes = [ctypes.c_void_p, ctypes.c_uint]
        k32.TerminateProcess(k32.GetCurrentProcess(), exit_code)
    os._exit(exit_code)


if __name__ == "__main__":
    main()
