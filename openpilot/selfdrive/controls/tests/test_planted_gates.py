import math

from openpilot.selfdrive.controls.lib.latcontrol_pid import (OVERRIDE_FLOOR, OversteerGate, UNWIND_MIN_ANGLE,
                                                           WobbleGate, unwinding)

DT = 0.01


def run_gate(frames, gate=None):
  """frames: (seconds, output_torque, driver_torque, pressed). Returns (gate, last gated output)."""
  gate = gate or OversteerGate(DT)
  out = 0.0
  for seconds, torque, driver, pressed in frames:
    for _ in range(round(seconds / DT)):
      out = gate.update(torque, driver, pressed)
  return gate, out


def test_no_driver_full_torque():
  _, out = run_gate([(2.0, 1.0, 0.0, False)])
  assert out == 1.0


def test_driver_holding_against_fades_to_floor():
  _, out = run_gate([(1.0, -1.0, 1200.0, True)])
  assert abs(out - (-OVERRIDE_FLOOR)) < 0.01


def test_driver_pushing_same_way_is_not_gated():
  _, out = run_gate([(1.0, -1.0, -1200.0, True)])
  assert out == -1.0


def test_light_touch_below_threshold_is_not_gated():
  _, out = run_gate([(1.0, 1.0, -300.0, False)])
  assert out == 1.0


def test_comes_back_fast_when_openpilot_turns_to_agree():
  gate, _ = run_gate([(1.0, 1.0, -1500.0, True)])  # driver unwinding against openpilot
  _, out = run_gate([(0.15, -1.0, -1500.0, True)], gate)  # openpilot reverses to help
  assert out < -0.9


def test_comes_back_slowly_when_driver_lets_go():
  gate, _ = run_gate([(1.0, 1.0, -1500.0, True)])
  _, out = run_gate([(0.15, 1.0, 0.0, False)], gate)
  assert out < 0.8  # no snap back to full torque the instant the hands come off
  _, out = run_gate([(2.0, 1.0, 0.0, False)], gate)
  assert out > 0.98


def test_unwinding():
  assert unwinding(60.0, 80.0) and unwinding(-60.0, -80.0)  # heading back toward center from inside a turn
  assert not unwinding(90.0, 80.0)  # still turning in
  assert unwinding(-5.0, 20.0)  # crossing center must not select slower smoothing
  assert not unwinding(2.0, UNWIND_MIN_ANGLE - 1.0)  # small angles on a straight keep the wobble smoothing


def test_full_torque_back_at_once_when_letting_go_behind_the_request():
  gate, _ = run_gate([(1.0, 0.5, -1500.0, True)])  # driver holding the previous bend against openpilot
  slow = OversteerGate(DT)
  slow.weight = gate.weight
  fast_out = gate.update(1.0, 0.0, False, error=40.)  # lets go; openpilot 40 deg behind the new turn
  for _ in range(14):  # 0.15 s
    fast_out = gate.update(1.0, 0.0, False, error=40.)
  slow_out = 0.
  for _ in range(15):
    slow_out = slow.update(1.0, 0.0, False, error=2.)  # lets go near the target: keeps the gentle return
  assert fast_out > 0.95 and slow_out < 0.6


def test_wobble_gate_reduces_small_low_speed_oscillations():
  gate = WobbleGate(DT)
  requested, gated = [], []
  for frame in range(1500):
    request = 2.0 * math.sin(2.0 * math.pi * frame * DT)
    output, _ = gate.update(request, 5.0)
    if frame >= 1000:
      requested.append(request)
      gated.append(output)
  assert max(gated) - min(gated) < 0.8 * (max(requested) - min(requested))


def test_wobble_gate_preserves_high_speed_requests():
  gate = WobbleGate(DT)
  for frame in range(200):
    request = 2.0 * math.sin(frame * DT)
    output, _ = gate.update(request, 12.0)
    assert output == request


def test_wobble_gate_releases_for_a_curve():
  gate = WobbleGate(DT)
  for _ in range(500):
    gate.update(0.0, 5.0)
  for _ in range(1000):
    gate.update(20.0, 5.0)
  output, _ = gate.update(21.0, 5.0)
  assert abs(output - 21.0) < 0.01


def test_gate_reset_does_not_reuse_previous_turn_or_driver_override():
  wobble = WobbleGate(DT)
  for _ in range(300):
    wobble.update(20.0, 5.0)
  wobble.reset()
  output, _ = wobble.update(-20.0, 5.0)
  assert output == -20.0

  override, _ = run_gate([(1.0, 1.0, -1000.0, True)])
  override.reset()
  assert override.update(1.0, 0.0, False) == 1.0

def test_disabling_planted_restores_stock_output(monkeypatch):
  from types import SimpleNamespace
  from openpilot.selfdrive.controls.lib import latcontrol_pid

  enabled = False
  monkeypatch.setattr(latcontrol_pid, 'Params', lambda: SimpleNamespace(get_bool=lambda key: enabled if key == 'PlantedSteering' else False))
  tune = SimpleNamespace(kpBP=[0.0], kpV=[0.1], kiBP=[0.0], kiV=[0.01], kf=0.001)
  cp = SimpleNamespace(steerLimitTimer=1.0, carFingerprint="HONDA_ACCORD_11G",
                       lateralTuning=SimpleNamespace(pid=tune, which=lambda: "pid"))
  ci = SimpleNamespace(get_steer_feedforward_function=lambda: lambda angle, speed: angle)
  controller = latcontrol_pid.LatControlPID(cp, None, ci, DT)
  car = SimpleNamespace(steeringAngleDeg=0.0, steeringRateDeg=0.0, steeringTorque=0.0,
                        steeringPressed=False, vEgo=8.0)
  vehicle = SimpleNamespace(get_steer_from_curvature=lambda curvature, speed, roll: math.radians(2.0))
  params = SimpleNamespace(roll=0.0, angleOffsetDeg=0.0)

  def output():
    controller._param_poll_time = 0.0
    controller.update(False, car, vehicle, params, False, 0.0, None, False, 0.0)
    return controller.update(True, car, vehicle, params, True, 0.0, None, False, 0.0)[0]

  stock_output = output()
  enabled = True
  planted_output = output()
  assert planted_output != stock_output
  enabled = False
  assert output() == stock_output


def test_planted_output_respects_controller_torque_limit(monkeypatch):
  from types import SimpleNamespace
  from openpilot.selfdrive.controls.lib import latcontrol_pid

  monkeypatch.setattr(latcontrol_pid, 'Params', lambda: SimpleNamespace(get_bool=lambda key: key == 'PlantedSteering'))
  tune = SimpleNamespace(kpBP=[0.0], kpV=[1.0], kiBP=[0.0], kiV=[0.1], kf=0.1)
  cp = SimpleNamespace(steerLimitTimer=1.0, carFingerprint="HONDA_ACCORD_11G",
                       lateralTuning=SimpleNamespace(pid=tune, which=lambda: "pid"))
  ci = SimpleNamespace(get_steer_feedforward_function=lambda: lambda angle, speed: angle)
  controller = latcontrol_pid.LatControlPID(cp, None, ci, DT)
  car = SimpleNamespace(steeringAngleDeg=0.0, steeringRateDeg=0.0, steeringTorque=0.0,
                        steeringPressed=False, vEgo=15.0)
  vehicle = SimpleNamespace(get_steer_from_curvature=lambda curvature, speed, roll: math.radians(100.0))
  params = SimpleNamespace(roll=0.0, angleOffsetDeg=0.0)
  for _ in range(100):
    torque, _, _ = controller.update(True, car, vehicle, params, False, 0.0, None, False, 0.0)
    assert -1.0 <= torque <= 1.0
  torque, _, _ = controller.update(False, car, vehicle, params, False, 0.0, None, False, 0.0)
  assert torque == 0.0
