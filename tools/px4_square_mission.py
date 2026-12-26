"""px4_square_mission.py — the flight logic of the step-4 GPS square, without ROS.

ROADMAP step-4: take off by itself, fly a square of side_m metres at alt_m
above the take-off point, land, and end. tools/px4_square_flight.py (the
ROS 2 node) calls SquareMission.step() at a fixed rate with the newest
VehicleLocalPosition, VehicleStatus and VehicleLandDetected from PX4 and
publishes what it returns: a TrajectorySetpoint (plus the OffboardControlMode
heartbeat) while `setpoint` is set, and each VehicleCommand in `commands`.

PX4 v1.17.0 behaviour this relies on (PX4 tree, msg/versioned/*.msg,
src/modules/commander): offboard mode can only be entered while setpoints
already stream, and is left (failsafe) when they stop; DO_SET_MODE (176)
with param1=1 (custom mode) and param2=6 (PX4_CUSTOM_MAIN_MODE_OFFBOARD);
COMPONENT_ARM_DISARM (400) param1=1 arms; NAV_LAND (21) lands and PX4
disarms by itself after touching down (COM_DISARM_LAND). Local position is
NED, so up is -z. Commands go over best-effort DDS and can be lost: each is
resent every cmd_period_s until VehicleStatus shows it took effect.
"""
from dataclasses import dataclass, field
import math

CMD_NAV_LAND = 21
CMD_DO_SET_MODE = 176
CMD_ARM_DISARM = 400
PX4_MODE_OFFBOARD = 6
NAV_OFFBOARD = 14
NAV_AUTO_LAND = 18
ARMED = 2
DISARMED = 1


def px4_topic(base, message_version):
    """PX4 v1.17 names the DDS topic of a message with MESSAGE_VERSION N > 0
    <base>_v<N> (uxrce_dds_client log: rt/fmu/out/vehicle_status_v1)."""
    return f"{base}_v{message_version}" if message_version else base


@dataclass
class Position:
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    xy_valid: bool
    z_valid: bool


@dataclass
class Status:
    nav_state: int
    arming_state: int
    pre_flight_checks_pass: bool


@dataclass
class Command:
    command: int
    param1: float = 0.0
    param2: float = 0.0


@dataclass
class Setpoint:
    position: tuple
    yaw: float = math.nan   # NaN: PX4 keeps the current heading


@dataclass
class Output:
    phase: str
    setpoint: Setpoint = None
    commands: list = field(default_factory=list)
    done: bool = False
    failed: str = None


class SquareMission:
    def __init__(self, side_m=20.0, alt_m=5.0, tol_m=0.5, settle_s=2.0, settle_speed=0.3,
                 prestream_s=1.0, cmd_period_s=1.0, timeout_s=300.0):
        self.side, self.alt, self.tol = side_m, alt_m, tol_m
        self.settle_s, self.settle_speed = settle_s, settle_speed
        self.prestream_s, self.cmd_period, self.timeout = prestream_s, cmd_period_s, timeout_s
        self.phase = "wait"
        self.t0 = None             # first step
        self.stream_t0 = None      # first hold setpoint sent
        self.home = None           # (x, y, z) where the take-off starts
        self.last_cmd = {}         # command -> time last sent
        self.settled_since = None
        self.corners = []
        self.corner = 0
        self.result = None

    # -- helpers -------------------------------------------------------------
    def _due(self, now, command):
        last = self.last_cmd.get(command)
        if last is None or now - last >= self.cmd_period:
            self.last_cmd[command] = now
            return True
        return False

    def _near(self, p, target):
        d = math.dist((p.x, p.y, p.z), target)
        return d <= self.tol

    def _fail(self, why):
        self.result = Output(self.phase, done=True, failed=why)
        return self.result

    # -- one tick ------------------------------------------------------------
    def step(self, now, p, s, landed):
        if self.result is not None:
            return self.result
        if self.t0 is None:
            self.t0 = now
        if now - self.t0 > self.timeout:
            return self._fail(f"timeout after {self.timeout:.0f} s in phase {self.phase}")
        if self.phase in ("takeoff", "square") and s.nav_state != NAV_OFFBOARD:
            return self._fail(f"PX4 left offboard (nav_state {s.nav_state}) during {self.phase}")

        if self.phase == "wait":
            if not (p.xy_valid and p.z_valid and s.pre_flight_checks_pass):
                return Output("wait")
            self.phase = "prestream"
            self.home = (p.x, p.y, p.z)
            self.stream_t0 = now

        if self.phase == "prestream":
            out = Output("prestream", Setpoint(self.home))
            if s.nav_state == NAV_OFFBOARD and s.arming_state == ARMED:
                self.phase = "takeoff"
            elif now - self.stream_t0 >= self.prestream_s:
                if s.nav_state != NAV_OFFBOARD and self._due(now, CMD_DO_SET_MODE):
                    out.commands.append(Command(CMD_DO_SET_MODE, 1.0, float(PX4_MODE_OFFBOARD)))
                if s.arming_state != ARMED and self._due(now, CMD_ARM_DISARM):
                    out.commands.append(Command(CMD_ARM_DISARM, 1.0))
                return out
            else:
                return out

        x0, y0, z0 = self.home
        top = z0 - self.alt
        if self.phase == "takeoff":
            target = (x0, y0, top)
            speed = math.hypot(p.vx, p.vy, p.vz)
            if self._near(p, target) and speed < self.settle_speed:
                if self.settled_since is None:
                    self.settled_since = now
            else:
                self.settled_since = None
            if self.settled_since is None or now - self.settled_since < self.settle_s:
                return Output("takeoff", Setpoint(target))
            self.phase = "square"
            L = self.side
            self.corners = [(x0 + L, y0, top), (x0 + L, y0 + L, top), (x0, y0 + L, top), (x0, y0, top)]
            self.corner = 0

        if self.phase == "square":
            if self._near(p, self.corners[self.corner]):
                self.corner += 1
            if self.corner < len(self.corners):
                return Output("square", Setpoint(self.corners[self.corner]))
            self.phase = "land"

        # land: no more setpoints (PX4 runs AUTO_LAND itself)
        out = Output("land")
        if s.nav_state != NAV_AUTO_LAND and s.arming_state == ARMED and self._due(now, CMD_NAV_LAND):
            out.commands.append(Command(CMD_NAV_LAND))
        if landed and s.arming_state == DISARMED:
            self.result = Output("land", done=True)
            return self.result
        return out
