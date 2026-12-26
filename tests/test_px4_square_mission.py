"""Spec for tools/px4_square_mission.py, the flight logic of the step-4 GPS
square (ROADMAP step-4: take off by itself, fly a 20 m square, land, end).

Pure Python, no ROS: the ROS 2 node (tools/px4_square_flight.py) feeds it
what PX4 publishes and sends what it returns. PX4 v1.17.0 facts it is built
on (read in the PX4 tree, msg/versioned/*.msg and commander):
- offboard needs a stream of OffboardControlMode + TrajectorySetpoint BEFORE
  the switch, and keeps needing it (>2 Hz) while in offboard;
- switch: VehicleCommand DO_SET_MODE (176) param1=1, param2=6
  (PX4_CUSTOM_MAIN_MODE_OFFBOARD); arm: COMPONENT_ARM_DISARM (400) param1=1;
  land: NAV_LAND (21); a command can be lost, so it is resent every
  cmd_period_s until the state shows it took effect, never faster;
- VehicleStatus: nav_state OFFBOARD=14, AUTO_LAND=18; arming_state
  ARMED=2, DISARMED=1; pre_flight_checks_pass;
- VehicleLocalPosition is NED: up is -z; xy_valid/z_valid.
The square: corners (x0+L, y0), (x0+L, y0+L), (x0, y0+L), (x0, y0) at the
take-off height, a corner counts as reached within tol_m in 3D.
Ends: done when landed and disarmed; failed (with the phase) on timeout or
when PX4 leaves offboard by itself before the landing (a failsafe).
"""
import importlib.util
import math

import pytest

from conftest import TOOLS

spec = importlib.util.spec_from_file_location("px4_square_mission", TOOLS / "px4_square_mission.py")
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

OFFBOARD, AUTO_LAND, LOITER = 14, 18, 4
ARMED, DISARMED = 2, 1


def pos(x=0.0, y=0.0, z=0.0, v=0.0, valid=True):
    return m.Position(x=x, y=y, z=z, vx=v, vy=0.0, vz=0.0, xy_valid=valid, z_valid=valid)


def status(nav=LOITER, arm=DISARMED, checks=True):
    return m.Status(nav_state=nav, arming_state=arm, pre_flight_checks_pass=checks)


def cmds(out):
    return [c.command for c in out.commands]


def mission(**kw):
    kw = dict(dict(side_m=20.0, alt_m=5.0, tol_m=0.5, settle_s=2.0, prestream_s=1.0,
                   cmd_period_s=1.0, timeout_s=300.0), **kw)
    return m.SquareMission(**kw)


def to_offboard(ms, t=0.0, at=(1.0, 2.0, -0.1)):
    """Drive the mission until it is armed in offboard; return the time."""
    p = pos(*at)
    ms.step(t, p, status(), landed=True)
    t += 1.5
    ms.step(t, p, status(), landed=True)
    t += 0.1
    ms.step(t, p, status(nav=OFFBOARD, arm=ARMED), landed=True)
    return t


def test_waits_for_valid_position_and_checks_without_commands_or_setpoints():
    ms = mission()
    out = ms.step(0.0, pos(valid=False), status(), landed=True)
    assert out.phase == "wait" and out.setpoint is None and out.commands == []
    out = ms.step(1.0, pos(), status(checks=False), landed=True)
    assert out.phase == "wait" and out.commands == []


def test_streams_hold_setpoint_before_switching_then_sends_mode_and_arm():
    ms = mission()
    out = ms.step(0.0, pos(1.0, 2.0, -0.1), status(), landed=True)
    assert out.phase == "prestream"
    assert out.setpoint.position == pytest.approx((1.0, 2.0, -0.1))
    assert out.commands == []
    out = ms.step(0.5, pos(1.0, 2.0, -0.1), status(), landed=True)
    assert out.commands == []
    out = ms.step(1.1, pos(1.0, 2.0, -0.1), status(), landed=True)
    assert cmds(out) == [176, 400]
    mode, arm = out.commands
    assert (mode.param1, mode.param2) == (1.0, 6.0) and arm.param1 == 1.0


def test_mode_and_arm_are_resent_at_most_once_per_period():
    ms = mission()
    ms.step(0.0, pos(), status(), landed=True)
    assert cmds(ms.step(1.1, pos(), status(), landed=True)) == [176, 400]
    assert cmds(ms.step(1.5, pos(), status(), landed=True)) == []
    assert cmds(ms.step(2.2, pos(), status(), landed=True)) == [176, 400]
    # offboard taken but not armed yet: only the arm command again
    assert cmds(ms.step(3.3, pos(), status(nav=OFFBOARD), landed=True)) == [400]


def test_takeoff_goes_straight_up_from_where_it_was():
    ms = mission()
    t = to_offboard(ms)
    out = ms.step(t + 0.1, pos(1.0, 2.0, -0.1), status(OFFBOARD, ARMED), landed=True)
    assert out.phase == "takeoff"
    assert out.setpoint.position == pytest.approx((1.0, 2.0, -5.1))


def test_flies_the_four_corners_after_settling_then_lands():
    ms = mission()
    t = to_offboard(ms)
    s = status(OFFBOARD, ARMED)
    up = pos(1.0, 2.0, -5.0)
    out = ms.step(t + 1, up, s, landed=False)
    assert out.phase == "takeoff"   # reached, not settled yet
    out = ms.step(t + 3.5, up, s, landed=False)
    assert out.phase == "square"
    corners = [(21.0, 2.0), (21.0, 22.0), (1.0, 22.0), (1.0, 2.0)]
    t += 4
    for i, (x, y) in enumerate(corners):
        assert out.setpoint.position == pytest.approx((x, y, -5.1)), i
        t += 5
        out = ms.step(t, pos(x, y, -5.0), s, landed=False)
    assert out.phase == "land"
    assert cmds(out) == [21] and out.setpoint is None


def test_corner_needs_3d_tolerance_and_land_is_resent_until_taken():
    ms = mission()
    t = to_offboard(ms)
    s = status(OFFBOARD, ARMED)
    ms.step(t + 1, pos(1.0, 2.0, -5.1), s, landed=False)
    out = ms.step(t + 4, pos(1.0, 2.0, -5.1), s, landed=False)
    assert out.phase == "square"
    out = ms.step(t + 9, pos(21.0, 2.0, -3.0), s, landed=False)   # 2 m too low
    assert out.setpoint.position == pytest.approx((21.0, 2.0, -5.1))
    for x, y in [(21.0, 2.0), (21.0, 22.0), (1.0, 22.0), (1.0, 2.0)]:
        t += 5
        out = ms.step(t + 9, pos(x, y, -5.1), s, landed=False)
    assert out.phase == "land" and cmds(out) == [21]
    assert cmds(ms.step(t + 9.5, pos(1, 2, -5), s, landed=False)) == []
    assert cmds(ms.step(t + 10.1, pos(1, 2, -5), s, landed=False)) == [21]
    land = status(AUTO_LAND, ARMED)
    assert cmds(ms.step(t + 11.2, pos(1, 2, -2), land, landed=False)) == []
    out = ms.step(t + 20, pos(1, 2, 0), land, landed=True)
    assert not out.done                # landed but still armed
    out = ms.step(t + 23, pos(1, 2, 0), status(AUTO_LAND, DISARMED), landed=True)
    assert out.done and out.failed is None


def test_leaving_offboard_before_landing_is_a_failure():
    ms = mission()
    t = to_offboard(ms)
    out = ms.step(t + 1, pos(1.0, 2.0, -2.0), status(LOITER, ARMED), landed=False)
    assert out.done and "offboard" in out.failed and "takeoff" in out.failed


def test_timeout_fails_with_the_phase_it_was_in():
    ms = mission(timeout_s=10.0)
    ms.step(0.0, pos(valid=False), status(), landed=True)
    out = ms.step(10.5, pos(valid=False), status(), landed=True)
    assert out.done and "timeout" in out.failed and "wait" in out.failed


def test_yaw_is_held_at_nan_so_px4_keeps_its_heading():
    ms = mission()
    out = ms.step(0.0, pos(), status(), landed=True)
    assert math.isnan(out.setpoint.yaw)


def test_versioned_topic_names_follow_message_version():
    # PX4 v1.17 adds _v<N> to a topic whose message has MESSAGE_VERSION N > 0
    # (seen in uxrce_dds_client's log: rt/fmu/out/vehicle_status_v1)
    assert m.px4_topic("/fmu/out/vehicle_status", 1) == "/fmu/out/vehicle_status_v1"
    assert m.px4_topic("/fmu/in/vehicle_command", 0) == "/fmu/in/vehicle_command"
