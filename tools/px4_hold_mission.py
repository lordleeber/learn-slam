"""px4_hold_mission.py — the flight logic of step-5's Position-mode hold, without ROS.

ROADMAP step-5: take off, enter Position mode, hold hold_s seconds, land,
end by itself. tools/px4_hold_flight.py (the ROS 2 node) calls
HoldMission.step() with the newest VehicleLocalPosition, VehicleStatus and
VehicleLandDetected and the simulation's clock, publishes the offboard
setpoint while `setpoint` is set, sends each VehicleCommand in `commands`
and runs each PX4 shell command in `actions`.

PX4 v1.17.0 behaviour this relies on, besides what px4_square_mission.py
lists: DO_SET_MODE (176) param1=1, param2=3 = PX4_CUSTOM_MAIN_MODE_POSCTL
(src/modules/commander/px4_custom_mode.h), shown as nav_state 2; Position
mode needs a manual-control source (the node streams centred sticks), and
commander leaves it by itself (failsafe) when the local position becomes
invalid. In a failsafe PX4 lands or descends by itself (nav_state 18
AUTO_LAND or 12 DESCEND): the mission then sends no NAV_LAND over it.

Stick moves (step-21): moves=[(at_s, dur_s, pitch, roll)] deflect the
sticks for dur_s seconds, at_s seconds into the hold (Output.sticks =
(pitch, roll) in [-1, 1]; Position mode flies them as a velocity setpoint);
outside every move, and outside the hold, the sticks are centred. square()
builds four legs (pitch +, roll +, pitch -, roll -) with 2 s centred between
them, so the vehicle ends near where it started.
"""
import math
from dataclasses import dataclass, field
import importlib.util
from pathlib import Path

_spec = importlib.util.spec_from_file_location(
    "px4_square_mission", Path(__file__).with_name("px4_square_mission.py"))
sq = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sq)

Position, Status, Command, Setpoint, px4_topic = sq.Position, sq.Status, sq.Command, sq.Setpoint, sq.px4_topic
CMD_NAV_LAND, CMD_DO_SET_MODE, CMD_ARM_DISARM = sq.CMD_NAV_LAND, sq.CMD_DO_SET_MODE, sq.CMD_ARM_DISARM
PX4_MODE_OFFBOARD, NAV_OFFBOARD, NAV_AUTO_LAND = sq.PX4_MODE_OFFBOARD, sq.NAV_OFFBOARD, sq.NAV_AUTO_LAND
ARMED, DISARMED = sq.ARMED, sq.DISARMED
PX4_MODE_POSCTL = 3
NAV_POSCTL = 2
NAV_DESCEND = 12
PX4_LANDING = (NAV_AUTO_LAND, NAV_DESCEND)


@dataclass
class Output:
    phase: str
    setpoint: Setpoint = None
    commands: list = field(default_factory=list)
    actions: list = field(default_factory=list)
    done: bool = False
    failed: str = None
    sticks: tuple = (0.0, 0.0)     # (pitch, roll)


PAUSE_S = 2.0


def square(at_s, leg_s, stick):
    """Four legs of leg_s seconds at |stick|: forward, right, back, left,
    PAUSE_S centred between them."""
    step = leg_s + PAUSE_S
    return [(at_s, leg_s, stick, 0.0), (at_s + step, leg_s, 0.0, stick),
            (at_s + 2 * step, leg_s, -stick, 0.0), (at_s + 3 * step, leg_s, 0.0, -stick)]


def check_moves(moves):
    out = sorted((float(a), float(d), float(p), float(r)) for a, d, p, r in moves)
    for a, d, p, r in out:
        if not (math.isfinite(a) and a >= 0 and math.isfinite(d) and d > 0):
            raise ValueError(f"move at {a} s for {d} s: needs at >= 0 and a finite duration > 0")
        if not (abs(p) <= 1 and abs(r) <= 1):
            raise ValueError(f"move at {a} s: sticks ({p}, {r}) must be in [-1, 1]")
    for (a, d, *_), (b, *_) in zip(out, out[1:]):
        if b < a + d:
            raise ValueError(f"moves at {a} s and {b} s overlap")
    return out


class HoldMission:
    def __init__(self, alt_m=2.5, hold_s=60.0, events=(), moves=(), tol_m=0.3, settle_s=2.0, settle_speed=0.2,
                 prestream_s=1.0, cmd_period_s=1.0, mode_timeout_s=15.0, timeout_s=300.0):
        self.alt, self.hold_s, self.tol = alt_m, hold_s, tol_m
        self.events = sorted(events)
        self.moves = check_moves(moves)
        if self.moves and max(a + d for a, d, *_ in self.moves) > hold_s:
            raise ValueError(f"a move ends after the hold ({hold_s} s)")
        self.settle_s, self.settle_speed = settle_s, settle_speed
        self.prestream_s, self.cmd_period = prestream_s, cmd_period_s
        self.mode_timeout, self.timeout = mode_timeout_s, timeout_s
        self.phase = "wait"
        self.t0 = self.stream_t0 = self.mode_t0 = self.settled_since = None
        self.home = None
        self.last_cmd = {}
        self.hold_window = [None, None]
        self.fired = []          # (seconds into the hold, action)
        self._done_events = set()
        self.left_posctl = None
        self.result = None

    def _due(self, now, command):
        last = self.last_cmd.get(command)
        if last is None or now - last >= self.cmd_period:
            self.last_cmd[command] = now
            return True
        return False

    def _fail(self, why):
        self.result = Output(self.phase, done=True, failed=why)
        return self.result

    def _top(self):
        x0, y0, z0 = self.home
        return (x0, y0, z0 - self.alt)

    def _sticks(self, into):
        for a, d, pitch, roll in self.moves:
            if a <= into < a + d:
                return (pitch, roll)
        return (0.0, 0.0)

    def step(self, now, p, s, landed):
        if self.result is not None:
            return self.result
        if self.t0 is None:
            self.t0 = now
        if now - self.t0 > self.timeout:
            return self._fail(f"timeout after {self.timeout:.0f} s in phase {self.phase}")
        carry = []
        if self.phase == "takeoff" and s.nav_state != NAV_OFFBOARD:
            return self._fail(f"PX4 left offboard (nav_state {s.nav_state}) during takeoff")

        if self.phase == "wait":
            if not (p.xy_valid and p.z_valid and s.pre_flight_checks_pass):
                return Output("wait")
            self.phase, self.home, self.stream_t0 = "prestream", (p.x, p.y, p.z), now

        if self.phase == "prestream":
            out = Output("prestream", Setpoint(self.home))
            if s.nav_state == NAV_OFFBOARD and s.arming_state == ARMED:
                self.phase = "takeoff"
            else:
                if now - self.stream_t0 >= self.prestream_s:
                    if s.nav_state != NAV_OFFBOARD and self._due(now, CMD_DO_SET_MODE):
                        out.commands.append(Command(CMD_DO_SET_MODE, 1.0, float(PX4_MODE_OFFBOARD)))
                    if s.arming_state != ARMED and self._due(now, CMD_ARM_DISARM):
                        out.commands.append(Command(CMD_ARM_DISARM, 1.0))
                return out

        if self.phase == "takeoff":
            top = self._top()
            near = abs(p.x - top[0]) <= self.tol and abs(p.y - top[1]) <= self.tol and abs(p.z - top[2]) <= self.tol
            slow = (p.vx ** 2 + p.vy ** 2 + p.vz ** 2) ** 0.5 < self.settle_speed
            if near and slow:
                if self.settled_since is None:
                    self.settled_since = now
            else:
                self.settled_since = None
            if self.settled_since is None or now - self.settled_since < self.settle_s:
                return Output("takeoff", Setpoint(top))
            self.phase, self.mode_t0 = "posctl", now
            self.last_cmd.pop(CMD_DO_SET_MODE, None)

        if self.phase == "posctl":
            if s.nav_state == NAV_POSCTL:
                self.phase = "hold"
                self.hold_window[0] = now
            else:
                if now - self.mode_t0 > self.mode_timeout:
                    return self._fail(f"PX4 did not enter Position mode in {self.mode_timeout:.0f} s "
                                      f"(nav_state {s.nav_state})")
                out = Output("posctl", Setpoint(self._top()))
                if self._due(now, CMD_DO_SET_MODE):
                    out.commands.append(Command(CMD_DO_SET_MODE, 1.0, float(PX4_MODE_POSCTL)))
                return out

        if self.phase == "hold":
            into = now - self.hold_window[0]
            if s.nav_state != NAV_POSCTL:
                self.left_posctl = (into, s.nav_state)
                self.phase = "land"
                self.hold_window[1] = now
            else:
                out = Output("hold", sticks=self._sticks(into))
                for at, action in self.events:
                    if into >= at and (at, action) not in self._done_events:
                        self._done_events.add((at, action))
                        self.fired.append((into, action))
                        out.actions.append(action)
                if into < self.hold_s:
                    return out
                self.phase = "land"
                self.hold_window[1] = now
                carry = out.actions        # an event due on this last tick still runs (self-review)

        out = Output("land", actions=carry)
        if s.nav_state not in PX4_LANDING and s.arming_state == ARMED and self._due(now, CMD_NAV_LAND):
            out.commands.append(Command(CMD_NAV_LAND))
        if landed and s.arming_state == DISARMED:
            self.result = Output("land", done=True)
            return self.result
        return out
