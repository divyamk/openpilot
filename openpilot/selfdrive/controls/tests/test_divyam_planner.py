import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.car.honda_signd import SIGN_RECORD, SIGN_SERVICE, SIGN_STOP, SIGN_VERSION
from openpilot.selfdrive.controls.lib.accel_boost import CommaAccelBoost
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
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
