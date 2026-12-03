"""Behavior and MVL parity checks for the Accord planted-steering repair."""
import math
import subprocess
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.selfdrive.controls.lib import latcontrol_pid

DT = 0.01
BASELINE = "b1e81e15580e9a5455cfe9a40f5275efe04b5885"


def make_controller(monkeypatch, enabled=True, fingerprint=CAR.HONDA_ACCORD_11G):
  flags = {"PlantedSteering": enabled, "ShowDebugInfo": False}
  clock = [0.]
  monkeypatch.setattr(latcontrol_pid, "Params", lambda: NS(get_bool=lambda key: flags[key]))
  monkeypatch.setattr(latcontrol_pid.time, "monotonic", lambda: clock[0])
  cp = CarInterface.get_non_essential_params(fingerprint)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, fingerprint)
  ci = NS(get_steer_feedforward_function=lambda: lambda angle, speed: angle)
  controller = latcontrol_pid.LatControlPID(cp, cp_sp, ci, DT)
  car = NS(vEgo=8., steeringAngleDeg=0., steeringRateDeg=0., steeringTorque=0., steeringPressed=False)
  params = NS(roll=0., angleOffsetDeg=0.)
  return controller, flags, clock, car, params, (cp, cp_sp, ci)


def step(controller, car, params, request, *, active=True, limited=False):
  vm = NS(get_steer_from_curvature=lambda curvature, speed, roll: math.radians(request))
  return controller.update(active, car, vm, params, limited, 0., None, False, 0.)


@pytest.mark.parametrize("target_angle", [2., -2., 50., -50.])
def test_steady_request_settles_within_one_second(monkeypatch, target_angle):
  controller, _, _, car, params, _ = make_controller(monkeypatch)
  car.vEgo = 5.
  for _ in range(500):
    step(controller, car, params, 0.)
  for _ in range(100):
    _, target, _ = step(controller, car, params, target_angle)
  assert abs(target - target_angle) < abs(target_angle) * 0.01


def test_small_target_oscillations_are_attenuated_without_steady_bias(monkeypatch):
  controller, _, _, car, params, _ = make_controller(monkeypatch)
  car.vEgo = 5.
  targets = []
  for frame in range(1500):
    request = 2. * math.sin(2. * math.pi * frame * DT)
    _, target, _ = step(controller, car, params, request)
    if frame >= 1000:
      targets.append(target)
  assert np.ptp(targets) < 0.6 * 4.
  for _ in range(100):
    _, target, _ = step(controller, car, params, 2.)
  assert target == pytest.approx(2., abs=0.02)


def test_reversing_turns_is_symmetric_and_has_no_persistent_reduction(monkeypatch):
  trajectories = []
  for side in [-1., 1.]:
    controller, _, _, car, params, _ = make_controller(monkeypatch)
    car.steeringAngleDeg = side * 60.
    targets = []
    for request in np.concatenate((np.full(100, 140.), np.linspace(140., 50., 151), np.full(100, 50.),
                                   np.linspace(50., -70., 201), np.full(100, -70.))):
      torque, target, _ = step(controller, car, params, side * float(request))
      assert abs(torque) <= 1.
      targets.append(target * side)
    trajectories.append(targets)
    assert targets[350] == pytest.approx(50., abs=0.5)
    assert targets[-1] == pytest.approx(-70., abs=0.7)
  np.testing.assert_allclose(trajectories[0], trajectories[1], atol=1e-10)


def test_driver_press_does_not_step_the_angle_target(monkeypatch):
  controllers = [make_controller(monkeypatch)[0] for _ in range(2)]
  car = NS(vEgo=8., steeringAngleDeg=60., steeringRateDeg=0., steeringTorque=0., steeringPressed=False)
  params = NS(roll=0., angleOffsetDeg=0.)
  for request in np.concatenate((np.full(100, 140.), np.linspace(140., 50., 151))):
    for controller in controllers:
      step(controller, car, params, float(request))
  _, untouched, _ = step(controllers[0], car, params, 50.)
  car.steeringPressed, car.steeringTorque = True, 1000.
  _, driver_pressed, _ = step(controllers[1], car, params, 50.)
  assert driver_pressed == pytest.approx(untouched)


def test_integrator_waits_for_driver_opposition_to_recover(monkeypatch):
  controller, _, _, car, params, _ = make_controller(monkeypatch)
  car.vEgo = 8.
  car.steeringPressed, car.steeringTorque = True, -1000.
  for _ in range(100):
    step(controller, car, params, 2.)
  car.steeringPressed, car.steeringTorque = False, 0.
  before = controller.pid.i
  for _ in range(50):
    step(controller, car, params, 2.)
  assert controller.pid.i == before
  for _ in range(400):
    step(controller, car, params, 2.)
  assert controller.pid.i > before


def test_mode_change_clears_integral_only_after_disengagement(monkeypatch):
  controller, flags, clock, car, params, _ = make_controller(monkeypatch)
  for _ in range(100):
    step(controller, car, params, 2.)
  assert controller.pid.i > 0.
  integral = controller.pid.i
  flags["PlantedSteering"] = False
  clock[0] = 1.1
  step(controller, car, params, 2., limited=True)
  assert controller.planted and controller.pid.i == integral
  step(controller, car, params, 2., active=False)
  assert not controller.planted and controller.pid.i == 0.
  step(controller, car, params, 2.)
  assert controller.pid.i == pytest.approx(controller.pid.k_i * DT * 2.)


def test_other_pid_cars_cannot_apply_accord_tuning(monkeypatch):
  controller, _, _, _, _, _ = make_controller(monkeypatch, fingerprint=CAR.HONDA_CIVIC)
  assert not controller.planted
  assert controller.pid._k_p == controller._stock_kp
  assert controller.pid._k_i == controller._stock_ki


def test_disabled_derivative_cannot_poison_stock_output(monkeypatch):
  controller, _, _, car, params, _ = make_controller(monkeypatch, enabled=False)
  car.steeringRateDeg = float("nan")
  torque, _, _ = step(controller, car, params, 2.)
  assert math.isfinite(torque)
  car.steeringRateDeg = 0.
  assert math.isfinite(step(controller, car, params, 2.)[0])


@pytest.fixture(scope="module")
def mvl_controller_class():
  source = subprocess.check_output(["git", "show", f"{BASELINE}:openpilot/selfdrive/controls/lib/latcontrol_pid.py"], text=True)
  module = {"__name__": "mvl_latcontrol_pid_reference"}
  exec(compile(source, f"{BASELINE}:latcontrol_pid.py", "exec"), module)
  return module["LatControlPID"]


def test_disabled_mode_matches_actual_mvl_controller(monkeypatch, mvl_controller_class):
  controller, _, _, car, params, constructor_args = make_controller(monkeypatch, enabled=False)
  baseline = mvl_controller_class(*constructor_args, DT)
  for frame in range(1000):
    car.vEgo = 2. + frame % 300 / 10.
    car.steeringAngleDeg = 5. * math.sin(frame * DT)
    car.steeringRateDeg = 5. * math.cos(frame * DT)
    car.steeringPressed = 100 <= frame % 300 < 150
    params.angleOffsetDeg = math.sin(frame * DT / 5.)
    request = 6. * math.sin(frame * DT / 2.)
    active = frame % 200 != 0
    if not active:
      controller.reset()
      baseline.reset()
    actual = step(controller, car, params, request, active=active, limited=frame % 7 == 0)
    expected = step(baseline, car, params, request, active=active, limited=frame % 7 == 0)
    assert actual[0] == expected[0]
    assert actual[1] == expected[1]
    assert actual[2].to_dict() == expected[2].to_dict()


def test_diagnostics_are_opt_in_and_throttled(monkeypatch):
  controller, flags, clock, car, params, _ = make_controller(monkeypatch)
  messages = []
  monkeypatch.setattr(latcontrol_pid.cloudlog, "event", lambda name, **kwargs: messages.append((name, kwargs)))
  for frame in range(100):
    clock[0] = frame * DT
    step(controller, car, params, 2.)
  assert not messages
  flags["ShowDebugInfo"] = True
  for frame in range(100, 200):
    clock[0] = frame * DT
    step(controller, car, params, 2.)
  assert len(messages) == 2
  name, values = messages[-1]
  assert name == "planted_steering"
  assert set(values) == {"requestedAngle", "appliedAngle", "derivative", "torqueScale"}
  assert values["torqueScale"] == 1.
