from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.car.honda_signd import SIGN_RECORD, SIGN_SERVICE, SIGN_STOP, SIGN_VERSION, sign_payload
from openpilot.selfdrive.controls.lib import stop_line_assist as sla


class Messages(dict):
  def __init__(self, speed=6.0, velocities=(6., 2., 6.), positions=(0., 20., 40.), sign=True):
    super().__init__({
      "modelV2": NS(velocity=NS(x=list(velocities)), position=NS(x=list(positions))),
      "carState": NS(vEgo=speed, gasPressed=False, brakePressed=False),
      "selfdriveState": NS(enabled=True, experimentalMode=True),
      "radarState": NS(leadOne=NS(present=False, dRel=0.)),
      SIGN_SERVICE: SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP if sign else 125, 10_000_000_000),
    })
    self.logMonoTime = {"modelV2": 10_050_000_000, SIGN_SERVICE: 10_000_000_000}


@pytest.fixture
def assist(monkeypatch):
  flags = {"StopLineAssist": True}
  monkeypatch.setattr(sla, "Params", lambda: NS(get_bool=lambda key: flags[key]))
  obj = sla.StopLineAssist(0.05)
  obj.test_flags = flags
  return obj


def step(assist, sm, acceleration=0., active=True):
  sm.logMonoTime["modelV2"] += 50_000_000
  return assist.update(sm, sm["carState"].vEgo, acceleration, active)


def test_camera_payload_never_republishes_without_sign_frame():
  sign = NS(src=2, address=0x35E, dat=bytes([0, 0, 121]))
  payload = sign_payload([sign], 123)
  assert SIGN_RECORD.unpack(payload) == (SIGN_VERSION, SIGN_STOP, 123)
  assert sign_payload([NS(src=1, address=0x080, dat=bytes(64))], 456) is None
  assert sign_payload([NS(src=1, address=0x35E, dat=sign.dat)], 456) is None
  assert sign_payload([NS(src=2, address=0x35E, dat=bytes(2))], 456) is None


def test_rolling_stop_requires_camera_confirmation(assist):
  sm = Messages(sign=False)
  assert step(assist, sm) == (0., False)
  sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, sm.logMonoTime["modelV2"])
  acceleration, stop = step(assist, sm)
  assert acceleration < 0
  assert not stop
  assert assist.sign_stop_at is not None


@pytest.mark.parametrize("offset", [-4_000_000_000, 1_000_000_000])
def test_old_or_future_sign_cannot_confirm_stop(assist, offset):
  sm = Messages()
  sm[SIGN_SERVICE] = SIGN_RECORD.pack(SIGN_VERSION, SIGN_STOP, sm.logMonoTime["modelV2"] + offset)
  assert step(assist, sm) == (0., False)


def test_republished_old_sign_stays_expired(assist):
  sm = Messages(velocities=(6., 6., 6.))
  step(assist, sm)
  sm.logMonoTime["modelV2"] += 4_000_000_000
  sm.logMonoTime[SIGN_SERVICE] = sm.logMonoTime["modelV2"]
  sm["modelV2"].velocity.x = [6., 2., 6.]
  assert step(assist, sm) == (0., False)


def test_latched_stop_holds_and_releases(assist):
  sm = Messages()
  step(assist, sm)
  sm["modelV2"].velocity.x = [6., 6., 6.]
  sm["carState"].vEgo = 0.1
  acceleration, stop = step(assist, sm)
  assert stop and acceleration < 0
  for _ in range(21):
    acceleration, stop = step(assist, sm)
  assert not stop and assist.sign_stop_at is None
  assert assist.cooldown_until > assist.odo


@pytest.mark.parametrize("cancel", ["gas", "brake", "disengage", "experimental", "long_inactive", "toggle"])
def test_cancel_clears_latched_stop(assist, cancel):
  sm = Messages()
  step(assist, sm)
  assert assist.sign_stop_at is not None
  if cancel == "gas":
    sm["carState"].gasPressed = True
  elif cancel == "brake":
    sm["carState"].brakePressed = True
  elif cancel == "disengage":
    sm["selfdriveState"].enabled = False
  elif cancel == "experimental":
    sm["selfdriveState"].experimentalMode = False
  elif cancel == "toggle":
    assist.test_flags["StopLineAssist"] = False
    assist.counter = 50
  assert step(assist, sm, active=cancel != "long_inactive") == (0., False)
  assert assist.sign_stop_at is None and not assist.active


def test_toggle_is_polled_again(assist):
  sm = Messages(sign=False)
  for _ in range(50):
    step(assist, sm)
  assist.test_flags["StopLineAssist"] = False
  step(assist, sm)
  assert not assist.enabled


def test_lead_before_stop_prevents_assist(assist):
  sm = Messages()
  sm["radarState"].leadOne = NS(present=True, dRel=15.)
  assert step(assist, sm) == (0., False)


def test_full_stop_needs_no_honda_sign(assist):
  sm = Messages(velocities=(6., 3., 0.), positions=(0., 10., 20.), sign=False)
  acceleration, stop = step(assist, sm)
  assert acceleration < 0 and not stop


@pytest.mark.parametrize("velocity,position", [([6., np.nan, 0.], [0., 10., 20.]), ([6., 0.], [0.]),
                                             ([6., 0.], [10., 0.]), ([6., -1.], [0., 20.]), ([], [])])
def test_invalid_model_passes_through_and_cancels(assist, velocity, position):
  sm = Messages()
  step(assist, sm)
  sm["modelV2"].velocity.x = velocity
  sm["modelV2"].position.x = position
  assert step(assist, sm, -0.4) == (-0.4, False)
  assert not assist.active and assist.sign_stop_at is None


@pytest.mark.parametrize("acceleration", [-5., -2., -0.2, 0., 1.])
def test_assist_never_adds_throttle(assist, acceleration):
  sm = Messages(velocities=(6., 3., 0.), positions=(0., 10., 20.))
  for _ in range(20):
    result, _ = step(assist, sm, acceleration)
    assert np.isfinite(result) and result <= acceleration


def test_no_service_does_not_disable_model_stop_assist(assist):
  sm = Messages(velocities=(6., 3., 0.), positions=(0., 10., 20.))
  sm.logMonoTime.pop(SIGN_SERVICE)
  del sm[SIGN_SERVICE]
  assert step(assist, sm)[0] < 0
  assert not assist.failed
