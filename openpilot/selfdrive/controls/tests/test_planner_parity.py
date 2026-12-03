"""Compare the disabled custom planner against the actual pinned MVL planner and MPC."""
from pathlib import Path
import subprocess
import sys
from types import ModuleType

import numpy as np
import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.tests.test_divyam_planner import messages
from openpilot.selfdrive.modeld.constants import ModelConstants

BASELINE = "b1e81e15580e9a5455cfe9a40f5275efe04b5885"
REPO = Path(BASEDIR)
MPC_PATH = "openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py"
PLANNER_PATH = "openpilot/selfdrive/controls/lib/longitudinal_planner.py"
MPC_REFERENCE = "_divyam_mvl_mpc_reference"


@pytest.fixture(scope="module")
def mvl_planner():
  sources = {}
  for path in [MPC_PATH, PLANNER_PATH]:
    try:
      sources[path] = subprocess.check_output(["git", "show", f"{BASELINE}:{path}"], cwd=REPO, text=True)
    except subprocess.CalledProcessError:
      pytest.skip(f"Pinned MVL source {BASELINE} is required for parity comparison")
  mpc = ModuleType(MPC_REFERENCE)
  mpc.__file__ = str(REPO / MPC_PATH)
  exec(compile(sources[MPC_PATH], mpc.__file__, "exec"), mpc.__dict__)
  sys.modules[MPC_REFERENCE] = mpc
  planner = ModuleType("_divyam_mvl_planner_reference")
  planner.__file__ = str(REPO / PLANNER_PATH)
  # Only redirect the import to the pinned MPC; leave all reference control logic intact.
  source = sources[PLANNER_PATH].replace("from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import",
                                         f"from {MPC_REFERENCE} import")
  exec(compile(source, planner.__file__, "exec"), planner.__dict__)
  yield planner.LongitudinalPlanner
  del sys.modules[MPC_REFERENCE]


@pytest.mark.parametrize("sp_boost", [False, True], ids=["mvl-learned-boost", "mvl-sp-boost"])
def test_disabled_features_match_pinned_mvl_for_800_cycles(mvl_planner, sp_boost):
  with OpenpilotPrefix():
    params = Params()
    for name in ["ComfortFollowing", "CommaAccelBoost", "StopLineAssist"]:
      params.put_bool(name, False, block=True)
    params.put_bool("AccelBoostSP", sp_boost, block=True)
    cp = CarInterface.get_non_essential_params(CAR.HONDA_ACCORD_11G)
    cp.openpilotLongitudinalControl = True
    cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.HONDA_ACCORD_11G)
    clock = [10_000_000_000]
    candidate = LongitudinalPlanner(cp, cp_sp, init_v=15., clock=lambda: clock[0])
    reference = mvl_planner(cp, cp_sp, init_v=15.)
    sm = messages()
    model = sm['modelV2']
    model.position.t = list(ModelConstants.T_IDXS)
    model.orientationRate.z = [0.] * len(ModelConstants.T_IDXS)
    model.meta.disengagePredictions.brakePressProbs = [0.0, 0.0]
    model.meta.disengagePredictions.gasPressProbs = [0.9, 0.9]
    predictions = model.init('leadsV3', 2)
    for prediction in predictions:
      prediction.prob = 1.
      prediction.a = [0., -2., -2., -2., -2., -2.]

    for frame in range(800):
      t = frame * 0.05
      clock[0] = 10_000_000_000 + frame * 50_000_000
      sm.logMonoTime['modelV2'] = clock[0]
      enabled = not (80 <= frame < 100 or 400 <= frame < 420)
      gas = 140 <= frame < 160 or 500 <= frame < 520
      stopped = 720 <= frame < 750
      speed = 0.05 if stopped else 15. + 2. * np.sin(t / 6.)
      accel = 0. if stopped else np.cos(t / 6.) / 3.
      sm['selfdriveState'].enabled = enabled
      sm['selfdriveState'].experimentalMode = frame < 600 or frame >= 650
      sm['carControl'].enabled = enabled
      sm['carControl'].longActive = enabled and not gas
      sm['controlsState'].longControlState = LongCtrlState.pid if enabled and not gas else LongCtrlState.off
      sm['carState'].vEgo = float(speed)
      sm['carState'].aEgo = float(accel)
      sm['carState'].standstill = stopped
      sm['carState'].gasPressed = gas
      sm['carState'].vCruise = 90.
      sm['carState'].vCruiseCluster = 90.
      model.action.desiredAcceleration = -0.5 if stopped else float(0.1 + 0.3 * np.sin(t))
      model.action.shouldStop = stopped
      model.action.desiredCurvature = float(0.008 * np.sin(t / 3.))
      model.position.x = (speed * np.asarray(ModelConstants.T_IDXS)).tolist()
      model.velocity.x = [float(speed)] * len(ModelConstants.T_IDXS)
      sm['radarState'].mdMonoTime = clock[0]
      for index, name in enumerate(['leadOne', 'leadTwo']):
        lead = getattr(sm['radarState'], name)
        lead.present = not (250 <= frame < 270)
        lead.modelProb = 1.
        lead.dRel = 6. if stopped else float(35. + 8. * np.sin(t / 5.) + index * 3.)
        lead.vLead = 0. if stopped else float(max(0., speed + 2. * np.cos(t / 5.)))
        lead.aLeadK = -2.5 if 230 <= frame < 250 else float(-0.4 * np.sin(t / 5.))
        lead.aLeadTau = 0.3
      candidate.update(sm)
      reference.update(sm)
      np.testing.assert_allclose(candidate.output_a_target, reference.output_a_target, rtol=0., atol=1e-9,
                                 err_msg=f"aTarget mismatch on frame {frame}")
      assert candidate.output_should_stop == reference.output_should_stop, frame
      assert candidate.mpc.source == reference.mpc.source, frame
      for attr in ['v_desired_trajectory', 'a_desired_trajectory', 'j_desired_trajectory']:
        np.testing.assert_allclose(getattr(candidate, attr), getattr(reference, attr), rtol=0., atol=1e-9,
                                   err_msg=f"{attr} mismatch on frame {frame}")
