import numpy as np
import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.honda_signd import SIGN_RECORD, SIGN_SERVICE, SIGN_STOP, SIGN_VERSION
from openpilot.selfdrive.controls.lib.accel_boost import CommaAccelBoost
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, get_cruise_accel
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP


class Messages(dict):
  pass


@pytest.fixture
def planner(monkeypatch):
  with OpenpilotPrefix():
    params = Params()
    params.put_bool("StopLineAssist", True, block=True)
    params.put_bool("AccelBoostSP", True, block=True)
    cp = CarInterface.get_non_essential_params(CAR.HONDA_ACCORD_11G)
    cp.openpilotLongitudinalControl = True
    cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.HONDA_ACCORD_11G)
    clock = [10_050_000_000]
    monkeypatch.setattr("openpilot.selfdrive.controls.lib.longitudinal_planner.supports_honda_signs", lambda cp: True)
    obj = LongitudinalPlanner(cp, cp_sp, init_v=6., clock=lambda: clock[0])
    obj.test_clock = clock
    yield obj


def messages():
  names = ['radarState', 'carState', 'carControl', 'controlsState', 'selfdriveState', 'modelV2',
           'carStateSP', 'liveMapDataSP', 'gpsLocation']
  sm = Messages({name: getattr(messaging.new_message(name), name) for name in names})
  sm.logMonoTime = {'modelV2': 10_050_000_000, SIGN_SERVICE: 10_000_000_000}
  sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, 10_000_000_000, 10_000_000_000)
  sm['carState'].vEgo = 6.
  sm['carState'].vCruise = 50.
  sm['carState'].vCruiseCluster = 50.
  sm['selfdriveState'].enabled = True
  sm['selfdriveState'].experimentalMode = True
  sm['selfdriveState'].personality = 1
  sm['controlsState'].longControlState = LongCtrlState.pid
  sm['modelV2'].velocity.x = [6., 2., 6.]
  sm['modelV2'].position.x = [0., 20., 40.]
  sm['modelV2'].position.t = [0., 2., 4.]
  sm['modelV2'].action.desiredAcceleration = 0.5
  return sm


def test_stop_intent_reaches_planner_and_releases(planner):
  sm = messages()
  planner.update(sm)
  assert planner.stop_line_assist.sign_stop_at is not None
  assert not planner.output_should_stop
  sm['carState'].vEgo = 0.1
  sm['modelV2'].velocity.x = [6., 6., 6.]
  for _ in range(2):
    sm.logMonoTime['modelV2'] += 50_000_000
    planner.test_clock[0] = sm.logMonoTime["modelV2"]
    planner.update(sm)
  assert planner.output_should_stop
  assert planner.output_a_target <= planner.stop_line_assist.cmd
  sm['controlsState'].longControlState = LongCtrlState.off
  sm['carState'].vEgo = 6.
  planner.update(sm)
  assert planner.stop_line_assist.sign_stop_at is None
  assert not planner.stop_line_assist.active
  assert not planner.output_should_stop


def test_disabled_experiments_keep_mvl_boost(planner):
  sm = messages()
  planner.params.put_bool("StopLineAssist", False, block=True)
  sm["controlsState"].longControlState = LongCtrlState.off
  planner.update(sm)
  sm["controlsState"].longControlState = LongCtrlState.pid
  planner.update(sm)
  assert isinstance(planner.active_accel_boost, AccelBoostSP)
  assert not planner.stop_line_assist.active
  sm["controlsState"].longControlState = LongCtrlState.off
  planner.params.put_bool("CommaAccelBoost", True, block=True)
  planner.test_clock[0] += 1_000_000_000
  planner.update(sm)
  assert isinstance(planner.active_accel_boost, CommaAccelBoost)
  planner.params.put_bool("CommaAccelBoost", False, block=True)
  planner.test_clock[0] += 1_000_000_000
  planner.update(sm)
  assert isinstance(planner.active_accel_boost, AccelBoostSP)
  assert planner.comma_accel_boost.total_boost == 0.


def test_stock_longitudinal_gets_no_comfort_or_stop_assist(planner, monkeypatch):
  sm = messages()
  planner.CP.openpilotLongitudinalControl = False
  observed = []
  original = planner.mpc.update

  def update(radar, **kwargs):
    observed.append(kwargs["comfort_following"])
    return original(radar, **kwargs)

  monkeypatch.setattr(planner.mpc, "update", update)
  planner.update(sm)
  assert observed == [False]
  assert not planner.stop_line_assist.active


def test_mvl_cruise_acceleration_limit_is_preserved():
  assert get_cruise_accel(False, 40., 25., 3., 0.05) <= 3.
  value = 0.
  for _ in range(100):
    value = get_cruise_accel(False, 40., 25., value, 0.05)
  assert value == pytest.approx(0.8)


def test_native_planner_and_longcontrol_complete_model_stop_without_creeping(planner):
  """Synthetic 20 m model stop: 20 Hz planning, 100 Hz control, clipped point-mass actuation.

  The plant has no additional actuator delay, camera inference or Honda CAN interface.
  """
  sm = messages()
  sm.logMonoTime.pop(SIGN_SERVICE)
  del sm[SIGN_SERVICE]
  planner.params.put_bool("CommaAccelBoost", True, block=True)
  sm["controlsState"].longControlState = LongCtrlState.off
  sm["selfdriveState"].enabled = False
  planner.test_clock[0] += 1_000_000_000
  sm.logMonoTime["modelV2"] = planner.test_clock[0]
  planner.update(sm)
  sm["selfdriveState"].enabled = True
  sm["carControl"].enabled = sm["carControl"].longActive = True
  sm["controlsState"].longControlState = LongCtrlState.pid

  cp_sp = CarInterface.get_non_essential_params_sp(planner.CP, CAR.HONDA_ACCORD_11G)
  controller = LongControl(planner.CP, cp_sp)
  position, speed, acceleration, stop_at = 0., 6., 0., 20.
  control_steps = round(planner.dt / DT_CTRL)
  held_frames = 0
  reached_standstill = False
  stop_requests = []
  for _ in range(600):
    car_state, model = sm["carState"], sm["modelV2"]
    car_state.vEgo, car_state.aEgo = speed, acceleration
    car_state.standstill = speed < 0.01
    model.velocity.x = np.linspace(speed, 0., 33).tolist()
    model.orientationRate.z = [0.] * 33
    model.position.x = np.linspace(0., max(stop_at - position, 0.), 33).tolist()
    model.position.t = np.linspace(0., 10., 33).tolist()
    model.action.desiredAcceleration = 0.3
    model.action.shouldStop = False
    planner.test_clock[0] += round(planner.dt * 1e9)
    sm.logMonoTime["modelV2"] = planner.test_clock[0]
    planner.update(sm)
    assert planner.mpc.solution_status == 0
    assert isinstance(planner.active_accel_boost, CommaAccelBoost)
    assert planner.active_accel_boost.total_boost == 0.
    if not stop_requests or stop_requests[-1] != planner.output_should_stop:
      stop_requests.append(planner.output_should_stop)

    for _ in range(control_steps):
      acceleration = float(controller.update(True, car_state, planner.output_a_target,
                                              planner.output_should_stop, (-3.5, 2.)))
      next_speed = max(0., speed + acceleration * DT_CTRL)
      position += (speed + next_speed) * DT_CTRL / 2.
      speed = next_speed
      car_state.vEgo, car_state.aEgo = speed, acceleration
    sm["controlsState"].longControlState = controller.long_control_state
    if speed == 0.:
      reached_standstill = True
    if reached_standstill:
      held_frames += 1
      assert speed == 0.
      assert planner.output_should_stop
      assert controller.long_control_state == LongCtrlState.stopping
      assert acceleration < 0.

  assert stop_requests == [False, True]
  assert held_frames >= 100
  assert abs(position - stop_at) < 1.0, f"Stopped at {position:.3f} m for a {stop_at:.1f} m target"
