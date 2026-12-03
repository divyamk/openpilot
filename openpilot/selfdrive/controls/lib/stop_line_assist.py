"""Assist model-planned stops and verified Honda stop-sign events."""
from enum import Enum, auto
import time

import numpy as np

from openpilot.common.params import Params
from openpilot.selfdrive.car.honda_signd import SIGN_SERVICE, SignObservation

STOP_V = 0.3
STANDSTILL_V = 0.15
MIN_TARGET_DIST = 0.3
ENGAGE_DECEL = -0.1
HOLD_ACCEL = -1.0
A_MIN = -3.0
JERK = 2.5
RELEASE_JERK = 4.0
LEAD_CLEARANCE = 5.0
SIGN_MEMORY = 3.0
MODEL_MAX_AGE = 0.25
INVALID_GRACE = 0.25
CLEAR_TIME = 0.5
LATCH_TIMEOUT = 10.0
OVERSHOOT_RELEASE = 3.0
ROLL_V = 2.6
ROLL_SPEED = (3.0, 12.0)
ROLL_DIST = (2.0, 35.0)
# Narrow tolerances cover the reproduced numerical jitter, not reverse travel.
VELOCITY_NOISE = 0.005
POSITION_NOISE = 0.005


class StopState(Enum):
  IDLE = auto()
  APPROACH = auto()
  HOLD = auto()
  CANCELLED = auto()
  HANDOFF = auto()


class StopLineAssist:
  def __init__(self, dt: float, sign_available: bool = False, clock=None):
    self.dt = dt
    self.params = Params()
    self.enabled = self.params.get_bool("StopLineAssist")
    self._requested_enabled = self.enabled
    self.sign_available = sign_available
    self._clock = clock or time.monotonic_ns
    self.counter = 0
    self.state = StopState.IDLE
    self.odo = 0.0
    self.cmd = 0.0
    self.sign_stop_at: float | None = None
    self.sign_seen_mono = 0
    self.consumed_sign_mono = 0
    self.invalid_t = 0.0
    self.clear_t = 0.0
    self.latch_t = 0.0

  @property
  def active(self) -> bool:
    return self.state in (StopState.APPROACH, StopState.HOLD, StopState.HANDOFF)

  @staticmethod
  def _plan(sm):
    model = sm["modelV2"]
    v = np.asarray(model.velocity.x, dtype=np.float64)
    x = np.asarray(model.position.x, dtype=np.float64)
    if (v.ndim != 1 or v.size == 0 or x.shape != v.shape or
        not np.all(np.isfinite(v)) or not np.all(np.isfinite(x)) or
        np.any(v < -VELOCITY_NOISE) or np.any(x < -POSITION_NOISE)):
      return None, None
    forward_x = np.maximum.accumulate(np.maximum(x, 0.0))
    if np.any(forward_x - x > POSITION_NOISE):
      return None, None
    return np.maximum(v, 0.0), forward_x

  @staticmethod
  def _lead_before(sm, dist: float) -> bool:
    lead = sm["radarState"].leadOne
    return bool(lead.present and lead.dRel < dist + LEAD_CLEARANCE)

  @staticmethod
  def _stop_distance(v, x):
    stopped = v < STOP_V
    # A plan starting at rest and accelerating is a departure, not a new stop.
    after_motion = np.maximum.accumulate(v >= STOP_V)
    indices = np.flatnonzero(stopped & after_motion)
    if indices.size:
      return float(x[indices[0]])
    if np.all(stopped):
      return 0.0
    return None

  def _observe_sign(self, sm, now: int):
    if not self.sign_available or not sm.logMonoTime.get(SIGN_SERVICE, 0):
      return
    observation = SignObservation.unpack(bytes(sm[SIGN_SERVICE]))
    if observation is None:
      return
    packet_age = (now - observation.received_mono) / 1e9
    event_age = (now - observation.event_mono) / 1e9
    if observation.event_mono > 0 and 0 <= packet_age < SIGN_MEMORY and 0 <= event_age < SIGN_MEMORY:
      self.sign_seen_mono = max(self.sign_seen_mono, observation.event_mono)

  def _cancel(self, cancel_model=True):
    self.consumed_sign_mono = max(self.consumed_sign_mono, self.sign_seen_mono)
    self.sign_stop_at = None
    self.cmd = 0.0
    self.clear_t = self.invalid_t = self.latch_t = 0.0
    self.state = StopState.CANCELLED if cancel_model else StopState.IDLE

  def _handoff(self):
    self.sign_stop_at = None
    self.state = StopState.HANDOFF if self.active else StopState.IDLE

  def _release(self, a_e2e: float):
    self.cmd += RELEASE_JERK * self.dt
    if self.cmd >= a_e2e:
      self.state = StopState.IDLE
      return a_e2e, False
    return min(a_e2e, self.cmd), False

  def _rolling_distance(self, sm, v_ego, v, x, now):
    if not self.sign_available or not (ROLL_SPEED[0] < v_ego < ROLL_SPEED[1]):
      return None
    if self.sign_seen_mono <= self.consumed_sign_mono or not 0 <= (now - self.sign_seen_mono) / 1e9 < SIGN_MEMORY:
      return None
    index = int(np.argmin(v))
    distance = float(x[index])
    if not (STOP_V <= v[index] < ROLL_V and ROLL_DIST[0] < distance < ROLL_DIST[1]):
      return None
    return None if self._lead_before(sm, distance) else distance

  def _target(self, sm, v_ego, v, x, now):
    if self.sign_stop_at is not None:
      remaining = self.sign_stop_at - self.odo
      self.latch_t += self.dt
      if (self._lead_before(sm, max(remaining, 0.0)) or
          (remaining < -OVERSHOOT_RELEASE and v_ego > STANDSTILL_V) or
          (self.state != StopState.HOLD and self.latch_t > LATCH_TIMEOUT)):
        self._handoff()
        return None
      if v_ego < STANDSTILL_V or self.state == StopState.HOLD:
        self.state = StopState.HOLD
        return HOLD_ACCEL
      return max(-v_ego ** 2 / (2 * max(remaining, MIN_TARGET_DIST)), A_MIN)

    distance = self._stop_distance(v, x)
    if distance is not None and not self._lead_before(sm, distance):
      required = -v_ego ** 2 / (2 * max(distance, MIN_TARGET_DIST))
      if self.active or required <= ENGAGE_DECEL or v_ego < STOP_V:
        self.clear_t = 0.0
        self.state = StopState.HOLD if v_ego < STANDSTILL_V else StopState.APPROACH
        return HOLD_ACCEL if self.state == StopState.HOLD else max(required, A_MIN)

    if self.active:
      # A single model blip must not release a stop; a sustained departure must.
      self.clear_t += self.dt
      if self.clear_t <= INVALID_GRACE and not self._lead_before(sm, 0.0):
        return self.cmd
      self._handoff()
      return None

    distance = self._rolling_distance(sm, v_ego, v, x, now)
    if distance is not None:
      self.consumed_sign_mono = self.sign_seen_mono
      self.sign_stop_at = self.odo + distance
      self.latch_t = 0.0
      return max(-v_ego ** 2 / (2 * max(distance, MIN_TARGET_DIST)), A_MIN)
    return None

  def update(self, sm, v_ego: float, a_e2e: float, active: bool = True) -> tuple[float, bool]:
    if self.counter % 50 == 0:
      self._requested_enabled = self.params.get_bool("StopLineAssist")
    if not active:
      self.enabled = self._requested_enabled
    self.counter += 1
    now = self._clock()
    self._observe_sign(sm, now)
    ss, cs = sm["selfdriveState"], sm["carState"]
    if (not active or not self.enabled or not ss.experimentalMode or not ss.enabled or
        cs.gasPressed or cs.brakePressed or not np.isfinite(v_ego) or not np.isfinite(a_e2e)):
      self._cancel(self.active or self.state == StopState.CANCELLED or cs.gasPressed or cs.brakePressed)
      return a_e2e, False

    self.odo += max(v_ego, 0.0) * self.dt
    v, x = self._plan(sm)
    model_age = (now - sm.logMonoTime.get("modelV2", 0)) / 1e9
    valid = v is not None and 0 <= model_age <= MODEL_MAX_AGE
    if self.state == StopState.CANCELLED:
      clear = valid and self._stop_distance(v, x) is None
      self.clear_t = self.clear_t + self.dt if clear else 0.0
      if self.clear_t >= CLEAR_TIME:
        self.state = StopState.IDLE
      else:
        return a_e2e, False

    if not valid:
      self.invalid_t += self.dt
      if self.active and self.state != StopState.HANDOFF and self.invalid_t <= INVALID_GRACE:
        return min(a_e2e, self.cmd), v_ego < STOP_V
      self._handoff()
      return self._release(a_e2e) if self.active else (a_e2e, False)
    self.invalid_t = 0.0
    if self.state == StopState.HANDOFF:
      return self._release(a_e2e)

    was_active = self.active
    target = self._target(sm, v_ego, v, x, now)
    if target is None:
      return self._release(a_e2e) if self.active else (a_e2e, False)
    if not was_active:
      self.cmd = a_e2e
      if self.state != StopState.HOLD:
        self.state = StopState.APPROACH
    self.cmd = float(np.clip(target, self.cmd - JERK * self.dt, self.cmd + RELEASE_JERK * self.dt))
    self.cmd = max(self.cmd, A_MIN)
    return min(a_e2e, self.cmd), self.state != StopState.HANDOFF and v_ego < STOP_V
