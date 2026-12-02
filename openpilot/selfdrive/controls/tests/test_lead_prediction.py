"""Lead trajectory, native MPC solver, and acceleration boost behavior."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.accel_boost import CommaAccelBoost
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc as mpc_module


def lead(distance=60., speed=15., acceleration=0., probability=1.):
  return SimpleNamespace(present=True, dRel=distance, vLead=speed, aLeadK=acceleration,
                         aLeadTau=1.5, modelProb=probability)


def controller(module, speed=15.):
  mpc = module.LongitudinalMpc.__new__(module.LongitudinalMpc)
  mpc.x0 = np.array([0., speed, 0.])
  return mpc


@pytest.mark.parametrize("acceleration", [[], [1.], [0.] * 5, [np.nan] * 6, [np.inf] * 6])
def test_invalid_lead_prediction_keeps_original_trajectory(acceleration):
  mpc = controller(mpc_module)
  observed = lead(acceleration=-1.)
  original = mpc.process_lead(None, observed)
  np.testing.assert_array_equal(mpc.process_lead(SimpleNamespace(a=acceleration), observed), original)


def test_low_confidence_keeps_original_trajectory():
  mpc = controller(mpc_module)
  observed = lead(probability=0.4)
  np.testing.assert_array_equal(mpc.process_lead(SimpleNamespace(a=[2.] * 6), observed), mpc.process_lead(None, observed))


def test_missing_lead_keeps_fake_lead_trajectory():
  mpc = controller(mpc_module)
  np.testing.assert_array_equal(mpc.process_lead(SimpleNamespace(a=[2.] * 6), None), mpc.process_lead(None, None))


def test_predicted_pullaway_moves_lead_forward():
  mpc = controller(mpc_module)
  observed = lead()
  original = mpc.process_lead(None, observed)
  predicted = mpc.process_lead(SimpleNamespace(a=[0., 1., 1., 1., 1., 1.]), observed)
  assert predicted[-1, 0] > original[-1, 0]
  np.testing.assert_array_equal(predicted[0], original[0])


def test_hard_braking_overrides_optimistic_prediction():
  mpc = controller(mpc_module, speed=30.)
  observed = lead(distance=20., speed=0., acceleration=-3.)
  original = mpc.process_lead(None, observed)
  predicted = mpc.process_lead(SimpleNamespace(a=[2.] * 6), observed)
  np.testing.assert_allclose(predicted, original)


def test_model_acceleration_is_capped():
  mpc = controller(mpc_module)
  observed = lead()
  np.testing.assert_array_equal(mpc.process_lead(SimpleNamespace(a=[100.] * 6), observed),
                                mpc.process_lead(SimpleNamespace(a=[2.] * 6), observed))


@pytest.mark.parametrize("count", [0, 1])
def test_update_accepts_incomplete_lead_list(count):
  mpc = mpc_module.LongitudinalMpc()
  mpc.set_cur_state(15., 0.)
  model = SimpleNamespace(leadsV3=[SimpleNamespace(a=[0.] * 6)] * count)
  mpc.update(model, SimpleNamespace(leadOne=lead(), leadTwo=lead()))
  assert mpc.solution_status == 0
  assert np.all(np.isfinite(mpc.v_solution))
  assert np.all(np.isfinite(mpc.a_solution))


def state(personality=log.LongitudinalPersonality.standard, x=None, t=None):
  return {"selfdriveState": SimpleNamespace(personality=personality, enabled=True, experimentalMode=True),
          "carState": SimpleNamespace(vEgo=10.),
          "modelV2": SimpleNamespace(position=SimpleNamespace(x=[0., 120.] if x is None else x,
                                                               t=[0., 10.] if t is None else t))}


@pytest.mark.parametrize("personality,expected", [(log.LongitudinalPersonality.relaxed, 0.),
                                                  (log.LongitudinalPersonality.standard, 0.25),
                                                  (log.LongitudinalPersonality.aggressive, 0.5)])
def test_personality_boost_settles_at_configured_amount(personality, expected):
  boost = CommaAccelBoost()
  sm = state(personality)
  for _ in range(400):
    result = boost.update(sm, 1.)
  assert result == pytest.approx(1. + expected, abs=1e-6)


@pytest.mark.parametrize("x,t", [([], []), ([0., 120.], []), ([0., 120.], [0.]),
                                 ([0., 120.], [0., 0.]), ([0., 120.], [2., 1.]),
                                 ([0., np.nan], [0., 10.]), ([0., 120.], [0., np.inf])])
def test_malformed_plan_clears_boost(x, t):
  boost = CommaAccelBoost()
  for _ in range(50):
    boost.update(state(), 1.)
  assert boost.total_boost > 0.
  assert boost.update(state(x=x, t=t), -0.4) == -0.4
  assert boost.total_boost == 0.


@pytest.mark.parametrize("flag", ["enabled", "experimentalMode"])
def test_inactive_boost_resets(flag):
  boost = CommaAccelBoost()
  sm = state()
  for _ in range(50):
    boost.update(sm, 1.)
  setattr(sm['selfdriveState'], flag, False)
  assert boost.update(sm, 1.) == 1.
  assert boost.total_boost == 0.


def test_curve_suppresses_boost():
  boost = CommaAccelBoost()
  for _ in range(50):
    boost.update(state(), 1.)
  assert boost.update(state(), -0.5, curve_offset=1.) == -0.5
  assert boost.total_boost == 0.


@pytest.mark.parametrize("distance,lead_speed,acceleration", [(60., 15., 1.), (20., 0., -3.)])
def test_native_solver_with_model_prediction(distance, lead_speed, acceleration):
  mpc = mpc_module.LongitudinalMpc()
  mpc.set_cur_state(15., 0.)
  observed = lead(distance=distance, speed=lead_speed, acceleration=acceleration)
  model = SimpleNamespace(leadsV3=[SimpleNamespace(a=[acceleration] * 6)] * 2)
  mpc.update(model, SimpleNamespace(leadOne=observed, leadTwo=observed))
  assert mpc.solution_status == 0
  assert np.all(np.isfinite(mpc.v_solution))
  assert np.all(np.isfinite(mpc.a_solution))
  if lead_speed == 0.:
    assert np.min(mpc.a_solution) < 0.
