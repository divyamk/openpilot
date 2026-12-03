"""Behavior regressions from the review of the 32369cc1 feature port."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.cereal import log
from openpilot.selfdrive.car.honda_signd import SIGN_RECORD, SIGN_SERVICE, SIGN_STOP, SIGN_VERSION
from openpilot.selfdrive.controls.lib import latcontrol_pid, stop_line_assist
from openpilot.selfdrive.controls.lib.accel_boost import CommaAccelBoost
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc


class StopMessages(dict):
  def __init__(self, rolling=True):
    speed = np.concatenate((np.linspace(6., 2., 17), np.linspace(2.1, 6., 16))) if rolling else np.linspace(6., 0., 33)
    super().__init__({
      "modelV2": NS(velocity=NS(x=speed.tolist()), position=NS(x=np.linspace(0., 40., 33).tolist()),
                    action=NS(shouldStop=False, desiredAcceleration=0.5)),
      "carState": NS(vEgo=6., gasPressed=False, brakePressed=False),
      "selfdriveState": NS(enabled=True, experimentalMode=True),
      "radarState": NS(leadOne=NS(present=False, dRel=0.)),
      SIGN_SERVICE: SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, 10_000_000_000),
    })
    self.logMonoTime = {"modelV2": 10_050_000_000, SIGN_SERVICE: 10_000_000_000}


def stop_step(assist, sm, acceleration=0.5):
  sm.logMonoTime["modelV2"] += 50_000_000
  return assist.update(sm, sm["carState"].vEgo, acceleration)


@pytest.fixture
def assist(monkeypatch):
  monkeypatch.setattr(stop_line_assist, "Params", lambda: NS(get_bool=lambda key: key == "StopLineAssist"))
  return stop_line_assist.StopLineAssist(0.05)


@pytest.mark.parametrize("noise", ["velocity", "position", "monotonicity"])
def test_tiny_plan_noise_preserves_existing_sign_hold(assist, noise):
  sm = StopMessages()
  stop_step(assist, sm)
  sm["carState"].vEgo = 0.1
  sm["modelV2"].velocity.x = [0.] * 33
  before_accel, before_stop = stop_step(assist, sm)
  assert before_stop
  if noise == "velocity":
    sm["modelV2"].velocity.x[30] = -0.001
  elif noise == "position":
    sm["modelV2"].position.x[0] = -0.001
  else:
    sm["modelV2"].position.x[-1] = sm["modelV2"].position.x[-2] - 0.001
  acceleration, should_stop = stop_step(assist, sm)
  assert should_stop, "One near-zero model sample must not cancel a held stop"
  assert acceleration <= before_accel + 4.0 * 0.05


@pytest.mark.parametrize("pedal", ["gasPressed", "brakePressed"])
def test_cancelled_sign_does_not_rearm_on_pedal_release(assist, pedal):
  sm = StopMessages()
  assert stop_step(assist, sm, acceleration=0.)[0] < 0.
  setattr(sm["carState"], pedal, True)
  for _ in range(10):
    assert stop_step(assist, sm, acceleration=0.) == (0., False)
  setattr(sm["carState"], pedal, False)
  assert stop_step(assist, sm, acceleration=0.) == (0., False), "The retained sign is the cancelled event"


def test_full_stop_assistance_continues_below_one_metre_per_second(assist):
  sm = StopMessages(rolling=False)
  sm["modelV2"].position.x = np.linspace(0., 5., 33).tolist()
  sm["carState"].vEgo = 1.1
  for _ in range(20):
    acceleration, _ = stop_step(assist, sm)
  assert acceleration < 0.
  sm["carState"].vEgo = 0.9
  sm["modelV2"].velocity.x = np.linspace(0.9, 0., 33).tolist()
  for _ in range(20):
    acceleration, _ = stop_step(assist, sm)
  assert acceleration <= 0., "Crossing 1 m/s must not release an unfinished model-planned stop"


def steering_controller(monkeypatch, enabled=True, clock=None):
  flags = {"PlantedSteering": enabled}
  monkeypatch.setattr(latcontrol_pid, "Params", lambda: NS(get_bool=lambda key: flags.get(key, False)))
  if clock is not None:
    monkeypatch.setattr(latcontrol_pid.time, "monotonic", lambda: clock[0])
  cp = CarInterface.get_non_essential_params(CAR.HONDA_ACCORD_11G)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.HONDA_ACCORD_11G)
  ci = NS(get_steer_feedforward_function=lambda: lambda angle, speed: angle)
  controller = latcontrol_pid.LatControlPID(cp, cp_sp, ci, 0.01)
  car = NS(vEgo=8., steeringAngleDeg=60., steeringRateDeg=0., steeringTorque=0., steeringPressed=False)
  params = NS(roll=0., angleOffsetDeg=0.)
  return controller, flags, car, params


def steering_step(controller, car, params, target, active=True):
  vehicle = NS(get_steer_from_curvature=lambda curvature, speed, roll: math.radians(target))
  return controller.update(active, car, vehicle, params, True, 0., None, False, 0.)


def test_compound_turn_settles_to_full_requested_angle(monkeypatch):
  controller, _, car, params = steering_controller(monkeypatch)
  for _ in range(100):
    steering_step(controller, car, params, 140.)
  for request in np.linspace(140., 50., 151):
    steering_step(controller, car, params, float(request))
  car.steeringAngleDeg = 20.
  for _ in range(100):
    _, applied, _ = steering_step(controller, car, params, 50.)
  assert applied == pytest.approx(50., abs=0.5), "A steady curve must not retain the previous unwind reduction"


def test_steering_setting_waits_until_lateral_control_is_inactive(monkeypatch):
  clock = [0.]
  controller, flags, car, params = steering_controller(monkeypatch, enabled=False, clock=clock)
  car.steeringAngleDeg = 0.
  clock[0] = 0.9
  flags["PlantedSteering"] = True
  steering_step(controller, car, params, 2., active=False)
  clock[0] = 0.95
  before = steering_step(controller, car, params, 2.)[0]
  clock[0] = 1.01
  after = steering_step(controller, car, params, 2.)[0]
  assert after == pytest.approx(before), "A delayed parameter poll must not apply gains while steering is active"


def test_countersteer_is_not_slower_than_returning_toward_center(monkeypatch):
  outputs = []
  for request in [1., -5.]:
    controller, _, car, params = steering_controller(monkeypatch)
    car.vEgo = 12.
    car.steeringAngleDeg = 30.
    steering_step(controller, car, params, 30.)
    outputs.append(steering_step(controller, car, params, request)[1])
  assert outputs[1] <= outputs[0], "A stronger return through center must not get a slower first response"


def radar_lead(probability=1.):
  return NS(present=True, dRel=86., vLead=0., aLeadK=0., aLeadTau=0.3, modelProb=probability)


def test_low_current_confidence_cannot_use_future_acceleration():
  mpc = LongitudinalMpc()
  mpc.set_cur_state(20., 0.)
  observed = radar_lead(probability=0.6)
  predicted = NS(prob=0.05, a=[0., 2., 2., 2., 2., 2.])
  np.testing.assert_allclose(mpc.process_lead(predicted, observed), mpc.process_lead(None, observed))


def test_predicted_pullaway_cannot_move_stopped_lead_farther_away():
  mpc = LongitudinalMpc()
  mpc.set_cur_state(20., 0.)
  observed = radar_lead()
  predicted = NS(prob=1., a=[0., 2., 2., 2., 2., 2.])
  reference = mpc.process_lead(None, observed)
  result = mpc.process_lead(predicted, observed)
  assert np.all(result[:, 0] <= reference[:, 0] + 1e-9)


def boost_messages():
  return {
    "selfdriveState": NS(personality=log.LongitudinalPersonality.aggressive, enabled=True, experimentalMode=True),
    "carState": NS(vEgo=10., gasPressed=False, brakePressed=False),
    "modelV2": NS(position=NS(x=[0., 120.], t=[0., 10.]),
                  action=NS(shouldStop=False, desiredCurvature=0., desiredAcceleration=1.)),
  }


@pytest.mark.parametrize("inhibit", ["braking", "stop_intent", "curve"])
def test_boost_does_not_override_braking_stop_or_curve(inhibit):
  boost = CommaAccelBoost()
  sm = boost_messages()
  for _ in range(200):
    boost.update(sm, 1.)
  requested = -0.25 if inhibit == "braking" else 0.1
  sm["modelV2"].action.shouldStop = inhibit == "stop_intent"
  sm["modelV2"].action.desiredCurvature = 0.03 if inhibit == "curve" else 0.
  assert boost.update(sm, requested) == pytest.approx(requested)
  assert boost.total_boost == 0.


def test_nonfinite_speed_does_not_poison_later_boost_updates():
  boost = CommaAccelBoost()
  sm = boost_messages()
  for _ in range(50):
    boost.update(sm, 1.)
  sm["carState"].vEgo = float("nan")
  boost.update(sm, 1.)
  sm["carState"].vEgo = 10.
  assert np.isfinite(boost.update(sm, 1.))
  assert np.isfinite(boost.total_boost)
