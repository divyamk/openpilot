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


def test_stopped_lead_stays_stopped_in_observed_extrapolation():
  mpc = controller(mpc_module, speed=20.)
  trajectory = mpc.process_lead(lead(distance=86., speed=0.))
  np.testing.assert_array_equal(trajectory[:, 0], 86.)
  np.testing.assert_array_equal(trajectory[:, 1], 0.)


def test_observed_braking_reduces_lead_speed_without_reverse_motion():
  mpc = controller(mpc_module)
  trajectory = mpc.process_lead(lead(speed=5., acceleration=-10.))
  assert trajectory[-1, 1] < 5.
  assert np.all(trajectory[:, 1] >= 0.)
  assert np.all(np.diff(trajectory[:, 0]) >= 0.)


@pytest.mark.parametrize("personality", [log.LongitudinalPersonality.relaxed,
                                         log.LongitudinalPersonality.standard,
                                         log.LongitudinalPersonality.aggressive])
def test_comfort_following_builds_extra_space_without_changing_personality(personality):
  speed = 20.
  gap = mpc_module.get_T_FOLLOW(personality) * speed + mpc_module.STOP_DISTANCE
  results = []
  for comfort, distance in [(False, gap), (True, gap), (True, gap + 6.)]:
    mpc = mpc_module.LongitudinalMpc()
    mpc.set_weights(personality=personality)
    observed = lead(distance=distance, speed=speed)
    for _ in range(40):
      mpc.set_cur_state(speed, 0.)
      mpc.update(SimpleNamespace(leadOne=observed, leadTwo=observed), personality=personality, comfort_following=comfort)
      assert mpc.solution_status == 0
    results.append(mpc.a_solution[1])
  assert abs(results[0]) < 0.01
  assert results[1] < -0.01
  assert abs(results[2]) < 0.01


def state(personality=log.LongitudinalPersonality.standard, x=None, t=None):
  return {"selfdriveState": SimpleNamespace(personality=personality, enabled=True, experimentalMode=True),
          "carState": SimpleNamespace(vEgo=10., gasPressed=False, brakePressed=False),
          "modelV2": SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredCurvature=0.),
                                     position=SimpleNamespace(x=[0., 120.] if x is None else x,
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
  sm = state()
  sm["modelV2"].action.desiredCurvature = 0.03
  assert boost.update(sm, 0.5) == 0.5
  assert boost.total_boost == 0.


@pytest.mark.parametrize("distance,lead_speed,acceleration", [(60., 15., 1.), (20., 0., -3.)])
@pytest.mark.parametrize("comfort", [False, True])
def test_native_solver_responds_to_observed_lead(distance, lead_speed, acceleration, comfort):
  mpc = mpc_module.LongitudinalMpc()
  mpc.set_cur_state(15., 0.)
  observed = lead(distance=distance, speed=lead_speed, acceleration=acceleration)
  mpc.update(SimpleNamespace(leadOne=observed, leadTwo=observed), comfort_following=comfort)
  assert mpc.solution_status == 0
  assert np.all(np.isfinite(mpc.v_solution))
  assert np.all(np.isfinite(mpc.a_solution))
  if lead_speed == 0.:
    assert np.min(mpc.a_solution) < 0.
