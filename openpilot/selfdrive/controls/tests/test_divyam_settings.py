from types import SimpleNamespace as NS

import pytest

from opendbc.car.structs import car
from openpilot.selfdrive.controls.plannerd import replay_clock
from openpilot.sunnypilot.sunnylink.capabilities import generate_capabilities
from openpilot.sunnypilot.sunnylink.tools.compile_settings_ui import compile_schema, DEFAULT_SRC
from openpilot.system.manager import process_config


def vehicle(fingerprint="HONDA_ACCORD_11G", tuning="pid", longitudinal=True):
  cp = car.CarParams.new_message()
  cp.carFingerprint = fingerprint
  cp.brand = "honda"
  cp.alphaLongitudinalAvailable = True
  cp.openpilotLongitudinalControl = longitudinal
  cp.lateralTuning.init(tuning)
  return cp


def params_with(cp=None, **values):
  if cp is not None:
    values["CarParamsPersistent"] = cp.to_bytes()
  return NS(get=lambda key: values.get(key), get_bool=lambda key: bool(values.get(key, False)))


@pytest.mark.parametrize("fingerprint,tuning,longitudinal,pid_available,long_available", [
  ("HONDA_ACCORD_11G", "pid", True, True, True),
  ("HONDA_ACCORD_11G", "pid", False, True, False),
  ("HONDA_ACCORD_11G", "torque", True, False, True),
  ("HONDA_CIVIC", "pid", True, False, False),
])
def test_capabilities_follow_actual_vehicle_configuration(fingerprint, tuning, longitudinal, pid_available, long_available):
  cp = vehicle(fingerprint, tuning, longitudinal)
  caps = generate_capabilities(params_with(cp, AlphaLongitudinalEnabled=True))
  assert caps["accord_pid"] is pid_available
  assert caps["accord_longitudinal"] is long_available


def test_missing_vehicle_cannot_enable_experiments():
  caps = generate_capabilities(params_with(AlphaLongitudinalEnabled=True))
  assert not caps["accord_pid"]
  assert not caps["accord_longitudinal"]


def experiment_items():
  schema = compile_schema(DEFAULT_SRC)
  developer = next(panel for panel in schema["panels"] if panel["id"] == "developer")
  experiments = next(section for section in developer["sections"] if section["id"] == "driving_experiments")
  return {item["key"]: item for item in experiments["items"]}


@pytest.mark.parametrize("key", ["ComfortFollowing", "CommaAccelBoost", "StopLineAssist"])
def test_longitudinal_settings_require_actual_accord_longitudinal(key):
  rules = experiment_items()[key]["enablement"]
  assert {"type": "not_engaged"} in rules
  assert {"type": "capability", "field": "accord_longitudinal", "equals": True} in rules


def test_planted_setting_requires_pid_and_no_torque_override():
  rules = experiment_items()["PlantedSteering"]["enablement"]
  assert {"type": "not_engaged"} in rules
  assert {"type": "capability", "field": "accord_pid", "equals": True} in rules
  assert {"type": "param", "key": "EnforceTorqueControl", "equals": False} in rules


def test_unverified_sign_decoder_never_runs():
  cp = vehicle()
  params = params_with(StopLineAssist=True)
  assert not process_config.honda_signs(True, params, cp)
  assert not process_config.honda_signs(True, params, None)


@pytest.mark.parametrize("started", [False, True])
@pytest.mark.parametrize("supported", [False, True])
@pytest.mark.parametrize("longitudinal", [False, True])
@pytest.mark.parametrize("enabled", [False, True])
def test_sign_decoder_requires_all_runtime_gates(monkeypatch, started, supported, longitudinal, enabled):
  monkeypatch.setattr(process_config, "supports_honda_signs", lambda cp: supported)
  result = process_config.honda_signs(started, params_with(StopLineAssist=enabled), vehicle(longitudinal=longitudinal))
  assert result is (started and supported and longitudinal and enabled)


def test_replay_clock_tracks_received_events_without_moving_backward(monkeypatch):
  monkeypatch.setenv("REPLAY", "1")
  sm = NS(logMonoTime={"modelV2": 10_000_000_000, "radarState": 9_999_000_000})
  clock = replay_clock(sm)
  assert clock() == 10_000_000_000
  sm.logMonoTime["customReservedRawData1"] = 10_001_000_000
  assert clock() == 10_001_000_000
  sm.logMonoTime = {"modelV2": 9_000_000_000}
  assert clock() == 10_001_000_000
  sm.logMonoTime["modelV2"] = 10_050_000_000
  assert clock() == 10_050_000_000


@pytest.mark.parametrize("replay", [None, "0", "true"])
def test_simulation_does_not_override_production_clock(monkeypatch, replay):
  monkeypatch.setenv("SIMULATION", "1")
  if replay is None:
    monkeypatch.delenv("REPLAY", raising=False)
  else:
    monkeypatch.setenv("REPLAY", replay)
  assert replay_clock(NS(logMonoTime={"modelV2": 10_000_000_000})) is None


def test_replay_sign_timestamp_uses_route_clock_and_live_input_uses_host_clock(monkeypatch):
  from openpilot.selfdrive.car.honda_signd import SIGN_SERVICE, SignObservation, SIGN_STOP
  from openpilot.selfdrive.controls.lib import stop_line_assist as sla
  from openpilot.selfdrive.controls.tests.test_stop_line_assist import Messages

  monkeypatch.setattr(sla, "Params", lambda: NS(get_bool=lambda key: True))
  monkeypatch.setattr(sla.time, "monotonic_ns", lambda: 100_000_000_000)
  sm = Messages()
  sign_time = sm.logMonoTime["modelV2"] + 1_000_000
  sm.logMonoTime[SIGN_SERVICE] = sign_time
  sm[SIGN_SERVICE] = SignObservation(SIGN_STOP, sign_time, sign_time).pack()

  monkeypatch.setenv("REPLAY", "1")
  replay_assist = sla.StopLineAssist(0.05, sign_available=True, clock=replay_clock(sm))
  assert replay_assist.update(sm, 6., 0.)[0] < 0.
  assert replay_assist.sign_stop_at is not None

  monkeypatch.delenv("REPLAY")
  live_assist = sla.StopLineAssist(0.05, sign_available=True, clock=replay_clock(sm))
  assert live_assist.update(sm, 6., 0.) == (0., False)
  assert live_assist.sign_stop_at is None
