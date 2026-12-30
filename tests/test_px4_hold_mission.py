"""Spec for tools/px4_hold_mission.py — the flight logic of step-5's hold,
without ROS (ROADMAP step-5: take off, enter Position mode, hold 60 s, land,
end by itself).

Take-off is offboard, as in step-4 (it needs no stick input). Then PX4 is
switched to Position mode: DO_SET_MODE (176) with param1=1 (custom mode),
param2=3 (PX4_CUSTOM_MAIN_MODE_POSCTL, px4_custom_mode.h); vehicle_status
shows it as nav_state 2 (NAVIGATION_STATE_POSCTL). Position mode flies on
the sticks; the node publishes centred sticks the whole time (that is a
pilot holding still), the mission only decides the phases. `now` is the
simulation's clock (seconds), so the 60 s are simulated seconds.

Timed events during the hold (`events=[(at_s, action)]`) come out once each
in Output.actions; the node carries them out (a PX4 shell command such as
`param set EKF2_EV_CTRL 0`). If PX4 leaves Position mode during the hold,
that is recorded (left_posctl: seconds into the hold and the new nav_state)
and the mission goes on to land: the negative test (EV fusion turned off)
expects exactly that, so it is a result, not a failure.
"""
import importlib.util
import math

import pytest

from conftest import TOOLS

spec = importlib.util.spec_from_file_location("px4_hold_mission", TOOLS / "px4_hold_mission.py")
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

POS = 2
OFF = 14
LAND = 18


def pos(x=0.0, y=0.0, z=0.0, v=0.0, ok=True):
    return m.Position(x, y, z, v, 0.0, 0.0, ok, ok)


def st(nav=4, arm=1, ok=True):
    return m.Status(nav, arm, ok)


def fly_to_hold(ms, alt=2.5):
    """Drive the mission from wait to the start of the hold; returns now."""
    t = 0.0
    ms.step(t, pos(), st(), False)
    t += 1.2
    out = ms.step(t, pos(), st(), False)
    assert {c.command for c in out.commands} == {176, 400}
    t += 0.1
    ms.step(t, pos(), st(OFF, 2), False)          # offboard + armed: take-off
    for _ in range(30):                            # settle at the top
        t += 0.1
        out = ms.step(t, pos(z=-alt), st(OFF, 2), False)
    assert out.phase == "posctl"
    return t


def test_constants_match_px4():
    assert m.PX4_MODE_POSCTL == 3
    assert m.NAV_POSCTL == POS


def test_waits_for_a_valid_position():
    ms = m.HoldMission()
    out = ms.step(0.0, pos(ok=False), st(), False)
    assert out.phase == "wait" and out.setpoint is None and not out.commands


def test_no_position_ever_times_out_in_wait():
    ms = m.HoldMission(timeout_s=30)
    ms.step(0.0, pos(ok=False), st(), False)
    out = ms.step(31.0, pos(ok=False), st(), False)
    assert out.done and "wait" in out.failed


def test_takeoff_then_asks_for_position_mode():
    ms = m.HoldMission(alt_m=2.5)
    t = fly_to_hold(ms)
    out = ms.step(t + 1.5, pos(z=-2.5), st(OFF, 2), False)
    assert out.phase == "posctl"
    assert any(c.command == 176 and c.param1 == 1 and c.param2 == 3 for c in out.commands)
    assert out.setpoint is not None                 # offboard keeps its setpoint until PX4 switches


def test_hold_lasts_hold_s_then_lands():
    ms = m.HoldMission(alt_m=2.5, hold_s=60)
    t = fly_to_hold(ms)
    out = ms.step(t + 0.1, pos(z=-2.5), st(POS, 2), False)
    assert out.phase == "hold" and out.setpoint is None
    out = ms.step(t + 59.9, pos(z=-2.5), st(POS, 2), False)
    assert out.phase == "hold" and not out.commands
    out = ms.step(t + 60.2, pos(z=-2.5), st(POS, 2), False)
    assert out.phase == "land" and [c.command for c in out.commands] == [21]
    assert ms.hold_window[0] == pytest.approx(t + 0.1)
    assert ms.hold_window[1] == pytest.approx(t + 60.2)
    out = ms.step(t + 70, pos(), st(LAND, 1), True)
    assert out.done and out.failed is None and ms.left_posctl is None


def test_events_fire_once_at_their_time():
    ms = m.HoldMission(hold_s=60, events=[(20.0, "param set EKF2_EV_CTRL 0")])
    t = fly_to_hold(ms)
    ms.step(t, pos(z=-2.5), st(POS, 2), False)
    assert not ms.step(t + 19.9, pos(z=-2.5), st(POS, 2), False).actions
    out = ms.step(t + 20.0, pos(z=-2.5), st(POS, 2), False)
    assert out.actions == ["param set EKF2_EV_CTRL 0"]
    assert not ms.step(t + 20.1, pos(z=-2.5), st(POS, 2), False).actions
    assert ms.fired == [(pytest.approx(20.0), "param set EKF2_EV_CTRL 0")]


def test_leaving_position_mode_is_recorded_and_the_mission_lands():
    ms = m.HoldMission(hold_s=60, events=[(20.0, "param set EKF2_EV_CTRL 0")])
    t = fly_to_hold(ms)
    ms.step(t, pos(z=-2.5), st(POS, 2), False)
    ms.step(t + 20.0, pos(z=-2.5), st(POS, 2), False)
    out = ms.step(t + 26.0, pos(z=-2.5), st(12, 2), False)    # PX4 failsafe: Descend
    assert ms.left_posctl == (pytest.approx(26.0), 12)
    assert out.phase == "land"
    assert not out.commands             # PX4 is already coming down: no NAV_LAND over it
    out = ms.step(t + 40, pos(), st(12, 1), True)
    assert out.done and out.failed is None


def test_landing_by_px4_itself_needs_no_command():
    ms = m.HoldMission(hold_s=10)
    t = fly_to_hold(ms)
    ms.step(t, pos(z=-2.5), st(POS, 2), False)
    out = ms.step(t + 3, pos(z=-2.5), st(LAND, 2), False)
    assert out.phase == "land" and not out.commands


def test_offboard_lost_during_takeoff_fails():
    ms = m.HoldMission()
    ms.step(0.0, pos(), st(), False)
    ms.step(1.2, pos(), st(), False)
    ms.step(1.3, pos(), st(OFF, 2), False)
    out = ms.step(1.4, pos(z=-1), st(4, 2), False)
    assert out.done and "offboard" in out.failed


def test_position_mode_refused_fails_after_timeout():
    ms = m.HoldMission(mode_timeout_s=10)
    t = fly_to_hold(ms)
    out = ms.step(t + 10.5, pos(z=-2.5), st(OFF, 2), False)
    assert out.done and "Position mode" in out.failed


def test_an_event_due_on_the_last_tick_of_the_hold_still_comes_out():
    # self-review: the land Output used to drop the actions of that tick
    ms = m.HoldMission(hold_s=60, events=[(59.97, "param set EKF2_EV_CTRL 0")])
    t = fly_to_hold(ms)
    ms.step(t, pos(z=-2.5), st(POS, 2), False)
    ms.step(t + 59.95, pos(z=-2.5), st(POS, 2), False)
    out = ms.step(t + 60.0, pos(z=-2.5), st(POS, 2), False)
    assert out.phase == "land"
    assert out.actions == ["param set EKF2_EV_CTRL 0"]


# ---- step-21: stick moves during the hold --------------------------------------
# A move (at_s, dur_s, pitch, roll) deflects the sticks for dur_s seconds,
# at_s seconds into the hold (Position mode flies the sticks as a velocity);
# outside every move the sticks are centred. square(at, leg, stick) is four
# legs (forward, right, back, left) with 2 s centred between them, so the
# vehicle ends near where it started.

def test_sticks_are_centred_without_moves():
    ms = m.HoldMission(hold_s=10)
    t = fly_to_hold(ms)
    assert ms.step(t, pos(z=-2.5), st(POS, 2), False).sticks == (0.0, 0.0)
    assert ms.step(t + 5, pos(z=-2.5), st(POS, 2), False).sticks == (0.0, 0.0)


def test_a_move_deflects_the_sticks_for_its_duration_only():
    ms = m.HoldMission(hold_s=30, moves=[(10.0, 3.0, 0.3, -0.2)])
    t = fly_to_hold(ms)
    ms.step(t, pos(z=-2.5), st(POS, 2), False)
    assert ms.step(t + 9.9, pos(z=-2.5), st(POS, 2), False).sticks == (0.0, 0.0)
    assert ms.step(t + 10.0, pos(z=-2.5), st(POS, 2), False).sticks == (0.3, -0.2)
    assert ms.step(t + 12.9, pos(z=-2.5), st(POS, 2), False).sticks == (0.3, -0.2)
    assert ms.step(t + 13.0, pos(z=-2.5), st(POS, 2), False).sticks == (0.0, 0.0)


def test_sticks_are_centred_outside_the_hold():
    ms = m.HoldMission(hold_s=5, moves=[(0.0, 5.0, 0.3, 0.0)])
    t = fly_to_hold(ms)
    assert ms.step(t + 0.1, pos(z=-2.5), st(OFF, 2), False).sticks == (0.0, 0.0)   # posctl
    assert ms.step(t + 0.2, pos(z=-2.5), st(POS, 2), False).sticks == (0.3, 0.0)   # hold
    out = ms.step(t + 6, pos(z=-2.5), st(POS, 2), False)
    assert out.phase == "land" and out.sticks == (0.0, 0.0)


def test_square_is_four_legs_with_pauses():
    assert m.square(40.0, 3.0, 0.3) == [(40.0, 3.0, 0.3, 0.0), (45.0, 3.0, 0.0, 0.3),
                                        (50.0, 3.0, -0.3, 0.0), (55.0, 3.0, 0.0, -0.3)]


@pytest.mark.parametrize("bad", [(-1.0, 3.0, 0.3, 0.0), (0.0, 0.0, 0.3, 0.0), (0.0, 3.0, 1.5, 0.0),
                                 (0.0, 3.0, 0.0, -1.2), (0.0, math.inf, 0.3, 0.0)])
def test_a_bad_move_is_refused(bad):
    with pytest.raises(ValueError):
        m.HoldMission(moves=[bad])


def test_overlapping_moves_are_refused():
    with pytest.raises(ValueError):
        m.HoldMission(moves=[(0.0, 3.0, 0.3, 0.0), (2.0, 3.0, 0.0, 0.3)])



def test_a_move_past_the_hold_is_refused():
    # review (step-21): a square that runs past hold_s would be cut short
    m.HoldMission(hold_s=30, moves=m.square(10.0, 3.0, 0.3))        # ends at 28 s: fine
    with pytest.raises(ValueError):
        m.HoldMission(hold_s=30, moves=m.square(20.0, 3.0, 0.3))    # ends at 38 s
