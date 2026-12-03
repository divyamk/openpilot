from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.car.honda_signd import SIGN_RECORD, SIGN_SERVICE, SIGN_STOP, SIGN_VERSION
from openpilot.selfdrive.controls.lib import stop_line_assist as sla


class Messages(dict):
  def __init__(self, speed=6.0, rolling=True, sign=True):
    velocity = np.concatenate((np.linspace(6., 2., 17), np.linspace(2.1, 6., 16))) if rolling else np.linspace(6., 0., 33)
    super().__init__({
      "modelV2": NS(velocity=NS(x=velocity.tolist()), position=NS(x=np.linspace(0., 40., 33).tolist())),
      "carState": NS(vEgo=speed, gasPressed=False, brakePressed=False),
      "selfdriveState": NS(enabled=True, experimentalMode=True),
      "radarState": NS(leadOne=NS(present=False, dRel=0.)),
      SIGN_SERVICE: SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP if sign else 0, 10_000_000_000 if sign else 0, 10_000_000_000),
    })
    self.logMonoTime = {"modelV2": 10_050_000_000, SIGN_SERVICE: 10_000_000_000}
    self.now = self.logMonoTime["modelV2"]


@pytest.fixture
def assist(monkeypatch):
  flags = {"StopLineAssist": True}
  monkeypatch.setattr(sla, "Params", lambda: NS(get_bool=lambda key: flags[key]))
  obj = sla.StopLineAssist(0.05, sign_available=True)
  obj.test_flags = flags
  return obj


def step(assist, sm, acceleration=0., active=True, fresh=True):
  sm.now += 50_000_000
  if fresh:
    sm.logMonoTime["modelV2"] = sm.now
  assist._clock = lambda: sm.now
  return assist.update(sm, sm["carState"].vEgo, acceleration, active)


def departure(sm):
  sm["modelV2"].velocity.x = np.linspace(sm["carState"].vEgo, 6., 33).tolist()


def test_rolling_stop_requires_available_validated_sign_support(assist):
  sm = Messages()
  assist.sign_available = False
  assert step(assist, sm) == (0., False)
  assist.sign_available = True
  assert step(assist, sm)[0] < 0
  assert assist.sign_stop_at is not None


def test_rolling_stop_requires_recent_event(assist):
  sm = Messages(sign=False)
  assert step(assist, sm) == (0., False)
  sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, sm.now, sm.now)
  assert step(assist, sm)[0] < 0


@pytest.mark.parametrize("event_offset,packet_offset", [(-4_000_000_000, 0), (1_000_000_000, 1_000_000_000), (0, -4_000_000_000)])
def test_invalid_event_or_packet_time_cannot_confirm(assist, event_offset, packet_offset):
  sm = Messages()
  sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, sm.now + event_offset, sm.now + packet_offset)
  assert step(assist, sm) == (0., False)


def test_packet_newer_than_model_is_valid_if_already_received(assist):
  sm = Messages()
  sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, sm.now + 1_000_000, sm.now + 1_000_000)
  sm.now += 2_000_000
  assist._clock = lambda: sm.now
  assert assist.update(sm, 6., 0.)[0] < 0


def test_fresh_packets_do_not_refresh_old_event(assist):
  sm = Messages()
  sm["modelV2"].velocity.x = [6.] * 33
  for _ in range(80):
    sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, 10_000_000_000, sm.now)
    step(assist, sm)
  sm["modelV2"].velocity.x[16] = 2.
  assert step(assist, sm) == (0., False)


def test_brief_event_survives_later_clear_packet(assist):
  sm = Messages()
  sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, 0, 10_000_000_000, sm.now)
  assert step(assist, sm)[0] < 0


def test_sign_hold_does_not_expire_from_timer_alone(assist):
  sm = Messages()
  step(assist, sm)
  sm["carState"].vEgo = 0.1
  departure(sm)
  for _ in range(300):
    acceleration, stop = step(assist, sm)
    assert stop
    assert acceleration <= 0.
  assert assist.state == sla.StopState.HOLD
  sm["carState"].gasPressed = True
  assert step(assist, sm, 0.5) == (0.5, False)
  sm["carState"].gasPressed = False
  for _ in range(20):
    assert step(assist, sm, 0.5) == (0.5, False)


@pytest.mark.parametrize("noise", ["velocity", "position", "monotonicity"])
def test_small_plan_noise_does_not_erase_hold(assist, noise):
  sm = Messages()
  step(assist, sm)
  sm["carState"].vEgo = 0.1
  sm["modelV2"].velocity.x = [0.] * 33
  assert step(assist, sm)[1]
  if noise == "velocity":
    sm["modelV2"].velocity.x[30] = -0.001
  elif noise == "position":
    sm["modelV2"].position.x[0] = -0.001
  else:
    sm["modelV2"].position.x[-1] = sm["modelV2"].position.x[-2] - 0.001
  assert step(assist, sm)[1]
  assert assist.sign_stop_at is not None


@pytest.mark.parametrize("pedal", ["gasPressed", "brakePressed"])
def test_pedal_release_cannot_reuse_sign_event(assist, pedal):
  sm = Messages()
  step(assist, sm)
  setattr(sm["carState"], pedal, True)
  for _ in range(10):
    assert step(assist, sm) == (0., False)
  setattr(sm["carState"], pedal, False)
  for _ in range(20):
    sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, 10_000_000_000, sm.now)
    assert step(assist, sm) == (0., False)
  sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, sm.now, sm.now)
  assert step(assist, sm)[0] < 0


def test_disengage_reengage_cannot_reuse_cancelled_sign(assist):
  sm = Messages()
  step(assist, sm)
  assert step(assist, sm, active=False) == (0., False)
  for _ in range(20):
    assert step(assist, sm) == (0., False)


def test_model_stop_cancel_requires_clearing_before_rearm(assist):
  sm = Messages(rolling=False, sign=False)
  step(assist, sm)
  sm["carState"].gasPressed = True
  step(assist, sm)
  sm["carState"].gasPressed = False
  for _ in range(30):
    assert step(assist, sm) == (0., False)
  departure(sm)
  for _ in range(11):
    step(assist, sm)
  sm["modelV2"].velocity.x[-1] = 0.
  assert step(assist, sm)[0] < 0


def test_starting_inactive_does_not_cancel_unseen_model_stop(assist):
  sm = Messages(rolling=False, sign=False)
  step(assist, sm, active=False)
  assert step(assist, sm)[0] < 0


def test_model_full_stop_continues_through_final_speed_and_holds(assist):
  sm = Messages(speed=1.1, rolling=False, sign=False)
  sm["modelV2"].position.x = np.linspace(0., 5., 33).tolist()
  for speed in (1.1, 0.99, 0.9, 0.3, 0.1, 0.):
    sm["carState"].vEgo = speed
    sm["modelV2"].velocity.x = np.linspace(speed, 0., 33).tolist()
    for _ in range(10):
      acceleration, stop = step(assist, sm, 0.5)
    assert acceleration <= 0.
    assert stop == (speed < sla.STOP_V)


def test_model_departure_releases_hold_smoothly(assist):
  sm = Messages(rolling=False, sign=False)
  step(assist, sm)
  sm["carState"].vEgo = 0.1
  sm["modelV2"].velocity.x = [0.] * 33
  for _ in range(20):
    step(assist, sm)
  departure(sm)
  previous = -1.
  for _ in range(30):
    acceleration, _ = step(assist, sm, 0.5)
    assert acceleration <= previous + sla.RELEASE_JERK * assist.dt + 1e-9
    previous = acceleration
  assert acceleration == 0.5 and not assist.active


@pytest.mark.parametrize("invalid", ["velocity", "position", "stale"])
def test_invalid_input_has_bounded_grace_then_controlled_handoff(assist, invalid):
  sm = Messages()
  step(assist, sm)
  sm["carState"].vEgo = 0.1
  for _ in range(20):
    step(assist, sm)
  previous = assist.cmd
  if invalid == "velocity":
    sm["modelV2"].velocity.x[10] = float("nan")
  elif invalid == "position":
    sm["modelV2"].position.x[10] = -10.
  for i in range(50):
    acceleration, stop = step(assist, sm, 0.5, fresh=invalid != "stale")
    assert acceleration <= previous + sla.RELEASE_JERK * assist.dt + 1e-9
    previous = acceleration
    if i == 0:
      assert stop
  assert acceleration == 0.5 and not assist.active
  assert assist.sign_stop_at is None


def test_no_sign_service_still_allows_model_planned_stops(assist):
  sm = Messages(rolling=False, sign=False)
  sm.logMonoTime.pop(SIGN_SERVICE)
  del sm[SIGN_SERVICE]
  assert step(assist, sm)[0] < 0


def test_nearer_lead_yields_to_existing_planner(assist):
  sm = Messages(rolling=False)
  sm["radarState"].leadOne = NS(present=True, dRel=10.)
  assert step(assist, sm) == (0., False)


@pytest.mark.parametrize("acceleration", [-5., -2., -0.2, 0., 1.])
def test_assist_never_adds_acceleration(assist, acceleration):
  sm = Messages(rolling=False)
  for _ in range(30):
    output, _ = step(assist, sm, acceleration)
    assert np.isfinite(output) and output <= acceleration


def test_toggle_disabled_cancels_and_preserves_consumed_event(assist):
  sm = Messages()
  step(assist, sm)
  assist.test_flags["StopLineAssist"] = False
  assist.counter = 50
  assert step(assist, sm, active=False) == (0., False)
  assist.test_flags["StopLineAssist"] = True
  assist.counter = 100
  step(assist, sm, active=False)
  for _ in range(20):
    assert step(assist, sm) == (0., False)


def test_pending_setting_does_not_apply_while_longitudinal_active(assist):
  sm = Messages(rolling=False, sign=False)
  assist.test_flags["StopLineAssist"] = False
  assist.counter = 49
  step(assist, sm, active=False)
  assert assist.enabled
  step(assist, sm)
  assert assist.enabled
  assert assist.active
  step(assist, sm, active=False)
  assert not assist.enabled
  assert not assist.active


def test_closed_loop_model_stop_has_one_approach_and_hold(assist):
  sm = Messages(rolling=False, sign=False)
  position, speed, target = 0., 6., 20.
  states = []
  for _ in range(600):
    sm["carState"].vEgo = speed
    sm["modelV2"].velocity.x = np.linspace(speed, 0., 33).tolist()
    sm["modelV2"].position.x = np.linspace(0., max(target - position, 0.), 33).tolist()
    acceleration, should_stop = step(assist, sm, 0.3)
    next_speed = max(0., speed + acceleration * assist.dt)
    position += (speed + next_speed) * assist.dt / 2
    speed = next_speed
    if not states or states[-1] != assist.state:
      states.append(assist.state)
    if speed == 0.:
      assert should_stop
  assert states == [sla.StopState.APPROACH, sla.StopState.HOLD]
  assert speed == 0.
  assert abs(position - target) < 1.0
