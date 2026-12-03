"""Comfort following, forecast independence, and longitudinal feature lifecycle."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.tests.test_divyam_planner import messages, planner as planner


def advance(planner, sm, ns=50_000_000):
  planner.test_clock[0] += ns
  sm.logMonoTime['modelV2'] = planner.test_clock[0]


def configure(planner, sm, comfort=False, boost=False):
  planner.params.put_bool("StopLineAssist", False, block=True)
  planner.params.put_bool("ComfortFollowing", comfort, block=True)
  planner.params.put_bool("CommaAccelBoost", boost, block=True)
  sm['controlsState'].longControlState = LongCtrlState.off
  sm['selfdriveState'].enabled = False
  advance(planner, sm, 1_000_000_000)
  planner.update(sm)
  sm['controlsState'].longControlState = LongCtrlState.pid
  sm['selfdriveState'].enabled = True
  advance(planner, sm)


def set_prediction(sm, acceleration=-1., probability=1.):
  leads = sm['modelV2'].init('leadsV3', 2)
  for lead in leads:
    lead.prob = probability
    lead.a = [0., acceleration, acceleration, acceleration, acceleration, acceleration]
  sm['radarState'].mdMonoTime = sm.logMonoTime['modelV2']
  for name in ['leadOne', 'leadTwo']:
    lead = getattr(sm['radarState'], name)
    lead.present = True
    lead.modelProb = 1.
    lead.dRel = 40.
    lead.vLead = 6.
    lead.aLeadK = 0.
    lead.aLeadTau = 0.3


def assert_forecast_independent(planner, acceleration, probability=1., observed_speed=20., gap=41., observed_probability=1.):
  """Compare full native planners under identical observed motion but conflicting forecasts."""
  planner.params.put_bool("ComfortFollowing", True, block=True)
  planner.params.put_bool("StopLineAssist", False, block=True)
  planner.params.put_bool("CommaAccelBoost", False, block=True)
  cp_sp = CarInterface.get_non_essential_params_sp(planner.CP, CAR.HONDA_ACCORD_11G)
  pair = [LongitudinalPlanner(planner.CP, cp_sp, init_v=20., clock=lambda: planner.test_clock[0]) for _ in range(2)]
  inputs = [messages(), messages()]
  for index, sm in enumerate(inputs):
    sm['carState'].vEgo = 20.
    sm['carState'].vCruise = sm['carState'].vCruiseCluster = 90.
    model = sm['modelV2']
    model.position.t = list(ModelConstants.T_IDXS)
    model.position.x = (20. * np.asarray(ModelConstants.T_IDXS)).tolist()
    model.velocity.x = [20.] * len(ModelConstants.T_IDXS)
    model.orientationRate.z = [0.] * len(ModelConstants.T_IDXS)
    set_prediction(sm, acceleration=acceleration if index else 0., probability=probability if index else 1.)
    for name in ['leadOne', 'leadTwo']:
      observed = getattr(sm['radarState'], name)
      observed.dRel, observed.vLead, observed.modelProb = gap, observed_speed, observed_probability
  for _ in range(100):
    planner.test_clock[0] += 50_000_000
    for obj, sm in zip(pair, inputs, strict=True):
      sm.logMonoTime['modelV2'] = planner.test_clock[0]
      sm['radarState'].mdMonoTime = planner.test_clock[0] - 50_000_000
      obj.update(sm)
      assert obj.comfort_following
      assert obj.mpc.solution_status == 0
    assert pair[0].output_a_target == pytest.approx(pair[1].output_a_target, abs=1e-12)
    assert pair[0].output_should_stop == pair[1].output_should_stop
    for attr in ['v_desired_trajectory', 'a_desired_trajectory', 'j_desired_trajectory']:
      np.testing.assert_allclose(getattr(pair[0], attr), getattr(pair[1], attr), rtol=0., atol=1e-12)


def test_comfort_following_is_opt_in(planner):
  assert not planner.comfort_following


@pytest.mark.parametrize('acceleration,probability', [(-2., 1.), (2., 1.), (-2., 0.05), (2., 0.05), (np.nan, 1.)])
def test_wrong_forecasts_cannot_change_planner_commands(planner, acceleration, probability):
  assert_forecast_independent(planner, acceleration, probability)


def test_setting_changes_wait_for_inactive_control(planner):
  sm = messages()
  configure(planner, sm)
  planner.params.put_bool("ComfortFollowing", True, block=True)
  planner.params.put_bool("CommaAccelBoost", True, block=True)
  advance(planner, sm, 1_000_000_000)
  planner.update(sm)
  assert not planner.comfort_following and not planner.use_comma_boost
  sm['controlsState'].longControlState = LongCtrlState.off
  planner.update(sm)
  assert planner.comfort_following and planner.use_comma_boost


def test_experiment_params_not_read_each_planner_frame(planner):
  count = []
  planner.params = SimpleNamespace(get_bool=lambda key: count.append(key) or False)
  planner._next_param_read = 0
  for _ in range(20):
    planner._update_experiment_params(active=False)
    planner.test_clock[0] += 50_000_000
  assert count == ["ComfortFollowing", "CommaAccelBoost"]
  for _ in range(20):
    planner._update_experiment_params(active=True)
    planner.test_clock[0] += 50_000_000
  assert len(count) == 2


def test_unsupported_vehicle_cannot_enable_comfort_or_boost(planner):
  planner.CP.carFingerprint = "HONDA_CIVIC"
  planner.params.put_bool("ComfortFollowing", True, block=True)
  planner.params.put_bool("CommaAccelBoost", True, block=True)
  planner.test_clock[0] += 1_000_000_000
  planner._update_experiment_params(active=False)
  assert not planner.comfort_following and not planner.use_comma_boost


def test_native_planner_receives_comfort_setting(planner, monkeypatch):
  sm = messages()
  configure(planner, sm, comfort=True)
  set_prediction(sm)
  seen = []
  update = planner.mpc.update

  def observed(radar, **kwargs):
    seen.append(kwargs["comfort_following"])
    return update(radar, **kwargs)

  monkeypatch.setattr(planner.mpc, "update", observed)
  planner.update(sm)
  assert seen == [True]
  assert planner.mpc.solution_status == 0
  assert np.isfinite(planner.output_a_target)


def test_active_stop_assist_cannot_be_overridden_by_boost(planner):
  sm = messages()
  configure(planner, sm, boost=True)
  planner.comma_accel_boost.bias_filter.x = 0.3
  planner.stop_line_assist = SimpleNamespace(active=True, update=lambda *args, **kwargs: (0.1, False))
  planner.update(sm)
  assert planner.comma_accel_boost.total_boost == 0.
  assert planner.output_a_target <= 0.1


def test_switching_boost_resets_dormant_modes(planner):
  sm = messages()
  configure(planner, sm, boost=True)
  planner.accel_boost_sp.boost = planner.accel_boost_sp.total_boost = 0.3
  planner.comma_accel_boost.bias_filter.x = 0.3
  configure(planner, sm, boost=False)
  assert planner.accel_boost_sp.boost == 0.
  assert planner.comma_accel_boost.total_boost == 0.
  assert planner.comma_accel_boost.bias_filter.x == 0.


def test_mvl_gas_override_learning_survives_longitudinal_override(planner):
  sm = messages()
  configure(planner, sm)
  planner.params.put_bool("AccelBoostSP", False, block=True)
  planner.accel_boost_sp.enabled = False
  planner.accel_boost_sp.frame = -1
  planner.accel_boost = AccelBoost()
  planner.active_accel_boost = planner.accel_boost
  sm['modelV2'].action.desiredAcceleration = 0.
  sm['carState'].aEgo = 1.
  planner.a_cruise = 1.
  planner.update(sm)
  assert planner.accel_boost.boost_eligible
  sm['carState'].gasPressed = True
  sm['controlsState'].longControlState = LongCtrlState.off
  for _ in range(10):
    advance(planner, sm)
    planner.update(sm)
  assert planner.accel_boost.total_boost > 0.


def test_retained_stop_setting_cannot_shape_unsupported_car(planner):
  sm = messages()
  planner.CP.carFingerprint = "HONDA_CIVIC"
  sm['modelV2'].velocity.x = np.linspace(6., 0., 33).tolist()
  sm['modelV2'].position.x = np.linspace(0., 5., 33).tolist()
  for _ in range(20):
    advance(planner, sm)
    planner.update(sm)
  assert not planner.stop_line_assist.active
  assert not planner.output_should_stop
  assert planner.output_a_target >= 0.
