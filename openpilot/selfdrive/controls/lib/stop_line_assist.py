"""Adjust model-planned stops; confirm rolling-stop conversion with fresh Honda sign data."""
import numpy as np

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.honda_signd import SIGN_RECORD, SIGN_VERSION, SIGN_STOP, SIGN_SERVICE

STOP_V = 0.3  # m/s
STOP_FRACTION = 0.90
STOP_MARGIN = 4.5  # m before the model's predicted stop
MIN_TARGET_DIST = 0.3  # m
MIN_SPEED = 1.0  # m/s
ENGAGE_DECEL = -0.6  # m/s2
LIGHT_COMFORT_DECEL = 1.6  # m/s2
LIGHT_HARD_GAP = 1.0  # m

ROLL_V = 2.6  # m/s, model's rolling-stop threshold
ROLL_MAX_DIST = 35.0  # m
ROLL_MIN_DIST = 2.0  # m
ROLL_SPEED = (3.0, 12.0)  # m/s
HOLD_TIME = 1.0  # s
COOLDOWN_DIST = 15.0  # m
STANDSTILL_V = 0.15  # m/s
HOLD_ACCEL = -1.0  # m/s2
OVERSHOOT_RELEASE = 3.0  # m past the latched stop
LATCH_TIMEOUT = 10.0  # s

A_MIN = -3.0  # m/s2
A_MIN_BP_V = [2.0, 4.0, 8.0]  # m/s
A_MIN_V = [-1.8, -2.2, A_MIN]  # m/s2
JERK = 2.5  # m/s3
RELEASE_JERK = 4.0  # m/s3
LEAD_CLEARANCE = 5.0  # m
SIGN_MEMORY = 3.0  # s since the actual camera message
SIGN_COMFORT_DECEL = 2.2  # m/s2
SIGN_SLOW_POINT_GAP = 1.0  # m
SIGN_STOP_FRACTION = 0.95
SIGN_STOP_MARGIN = 2.25  # m
TAIL_V = 3.0  # m/s
TAIL_A = (0.7, 1.6)  # m/s2 at standstill and TAIL_V
_TAIL_K = (TAIL_A[1] - TAIL_A[0]) / TAIL_V


def _floor(v_ego: float) -> float:
  return float(np.interp(v_ego, A_MIN_BP_V, A_MIN_V))


def _tail_a(v: float) -> float:
  """Braking (positive) on the tapered tail at speed v."""
  return TAIL_A[0] + _TAIL_K * v


def _tail_dist(v: float) -> float:
  """Distance to standstill from speed v (<= TAIL_V) following the tapered tail: integral of u / a(u) du."""
  v = min(max(v, 0.0), TAIL_V)
  return v / _TAIL_K - TAIL_A[0] / _TAIL_K ** 2 * float(np.log1p(_TAIL_K * v / TAIL_A[0]))


def _sign_decel(v_ego: float, remaining: float) -> float:
  """Calculate capped deceleration with a tapered low-speed tail."""
  remaining = max(remaining, MIN_TARGET_DIST)
  if v_ego > TAIL_V:
    room = remaining - _tail_dist(TAIL_V)
    if room > 0.5:
      a = -(v_ego * v_ego - TAIL_V * TAIL_V) / (2.0 * room)
    else:  # no room left for a tail: plain constant-decel stop
      a = -v_ego * v_ego / (2.0 * remaining)
  else:
    a = -_tail_a(v_ego) * max(1.0, _tail_dist(v_ego) / remaining)  # firmer only if short of room, never softer
  return max(min(a, 0.0), _floor(v_ego))


class StopLineAssist:
  def __init__(self, dt: float):
    self.dt = dt
    self.params = Params()
    self.enabled = self.params.get_bool("StopLineAssist")
    self.counter = 0
    self.failed = False  # any unexpected error switches the assist off for the drive; planning continues untouched

    self.odo = 0.0
    self.cmd = 0.0  # assist's own acceleration command while active
    self.active = False
    self.sign_stop_at: float | None = None  # odometer position of a latched stop-sign stop
    self.hold_t = 0.0
    self.latch_t = 0.0
    self.cooldown_until = -1.0
    self.sign_seen_mono = 0
    self.model_mono = 0

  @staticmethod
  def _plan(sm):
    model = sm['modelV2']
    v = np.asarray(model.velocity.x, dtype=np.float64)
    x = np.asarray(model.position.x, dtype=np.float64)
    if (v.size == 0 or x.shape != v.shape or v.ndim != 1 or
        not np.all(np.isfinite(v)) or not np.all(np.isfinite(x)) or
        np.any(v < 0) or np.any(x < 0) or np.any(np.diff(x) < 0)):
      return None, None
    return v, x

  @staticmethod
  def _lead_before(sm, dist: float) -> bool:
    lead = sm['radarState'].leadOne
    return bool(lead.present and lead.dRel < dist + LEAD_CLEARANCE)

  def _full_stop_target(self, sm, v_ego: float, v, x) -> float | None:
    """Decel to stop before a light/line the model already plans to stop at."""
    if v_ego < MIN_SPEED:
      return None
    stopped = np.nonzero(v < STOP_V)[0]
    if stopped.size == 0:
      return None
    stop_x = float(x[stopped[0]])
    if self._lead_before(sm, stop_x):
      return None
    target = max(MIN_TARGET_DIST, STOP_FRACTION * stop_x - STOP_MARGIN)
    if -v_ego * v_ego / (2.0 * target) > ENGAGE_DECEL:
      return None
    comfort = min(LIGHT_COMFORT_DECEL, _tail_a(v_ego))  # eases off in the last ~7 mph like the stop-sign tail
    a_margin = max(_sign_decel(v_ego, target), -comfort)  # aim short of the model, comfortably
    a_bound = _sign_decel(v_ego, stop_x - LIGHT_HARD_GAP)
    a = min(a_margin, a_bound)
    if v_ego <= TAIL_V:
      # Cap the assist at the tapered deceleration; stronger model braking still wins.
      a = max(a, -_tail_a(v_ego))
    return a

  def _rolling_stop_dist(self, sm, v_ego: float, v, x) -> float | None:
    """Distance to stop at if the model is planning a rolling stop (stop sign), else None."""
    if not (ROLL_SPEED[0] < v_ego < ROLL_SPEED[1]) or self.odo < self.cooldown_until:
      return None
    i = int(np.argmin(v))
    if v[i] >= ROLL_V or v[i] < STOP_V:  # a planned full stop is handled by the full-stop trigger
      return None
    slow_x = float(x[i])
    if not (ROLL_MIN_DIST < slow_x < ROLL_MAX_DIST) or self._lead_before(sm, slow_x):
      return None
    dist = max(MIN_TARGET_DIST, SIGN_STOP_FRACTION * slow_x - SIGN_STOP_MARGIN)
    # confirmed late (close to the sign): ease the stop point toward the slow point instead of braking harder
    comfortable = max(v_ego * v_ego - TAIL_V * TAIL_V, 0.0) / (2.0 * SIGN_COMFORT_DECEL) + _tail_dist(min(v_ego, TAIL_V))
    return max(dist, min(comfortable, slow_x - SIGN_SLOW_POINT_GAP))

  def _update_sign(self, sm):
    self.model_mono = sm.logMonoTime.get('modelV2', 0)
    if not sm.logMonoTime.get(SIGN_SERVICE, 0):
      return
    raw = bytes(sm[SIGN_SERVICE])
    if len(raw) != SIGN_RECORD.size:
      return
    version, code, received_mono = SIGN_RECORD.unpack(raw)
    age = (self.model_mono - received_mono) / 1e9
    if version == SIGN_VERSION and code == SIGN_STOP and 0 <= age < SIGN_MEMORY:
      self.sign_seen_mono = received_mono

  def _sign_confirmed(self) -> bool:
    age = (self.model_mono - self.sign_seen_mono) / 1e9
    return self.sign_seen_mono > 0 and 0 <= age < SIGN_MEMORY

  def reset(self):
    self.active = False
    self.cmd = 0.0
    self.sign_stop_at = None
    self.hold_t = self.latch_t = 0.0
    self.sign_seen_mono = 0

  def _target(self, sm, v_ego: float) -> float | None:
    v, x = self._plan(sm)
    if v is None:
      return None

    # latched stop-sign stop: brake to the latched point, hold briefly, then hand back to the model
    if self.sign_stop_at is not None:
      remaining = self.sign_stop_at - self.odo
      self.latch_t += self.dt
      overshot = remaining < -OVERSHOOT_RELEASE and v_ego > STANDSTILL_V
      if self._lead_before(sm, max(remaining, 0.0)) or overshot or self.latch_t > LATCH_TIMEOUT:
        self.sign_stop_at = None
        self.cooldown_until = self.odo + COOLDOWN_DIST
        return None
      if v_ego < STANDSTILL_V:
        self.hold_t += self.dt
        if self.hold_t >= HOLD_TIME:
          self.sign_stop_at = None
          self.cooldown_until = self.odo + COOLDOWN_DIST
          return None
        return HOLD_ACCEL
      self.hold_t = 0.0
      return _sign_decel(v_ego, remaining)

    full = self._full_stop_target(sm, v_ego, v, x)
    if full is not None:
      return full

    if self._sign_confirmed():
      dist = self._rolling_stop_dist(sm, v_ego, v, x)
      if dist is not None:
        self.sign_stop_at = self.odo + dist
        self.hold_t = self.latch_t = 0.0
        return _sign_decel(v_ego, dist)
    return None

  def update(self, sm, v_ego: float, a_e2e: float, active: bool = True) -> tuple[float, bool]:
    """Return acceleration and a low-speed stop request for a latched stop sign."""
    if self.counter % 50 == 0:
      self.enabled = self.params.get_bool("StopLineAssist")
    self.counter += 1

    ss, cs = sm['selfdriveState'], sm['carState']
    if (not active or not self.enabled or self.failed or not ss.experimentalMode or not ss.enabled or
        cs.gasPressed or cs.brakePressed or not np.isfinite(v_ego) or not np.isfinite(a_e2e)):
      self.reset()
      return a_e2e, False

    self.odo += max(v_ego, 0.0) * self.dt
    target = None
    if self.enabled and not self.failed:
      try:
        if self._plan(sm)[0] is None:
          self.reset()
          return a_e2e, False
        self._update_sign(sm)
        target = self._target(sm, v_ego)
      except Exception:
        cloudlog.exception("stop_line_assist: disabled after an error")
        self.failed = True
        self.reset()
        return a_e2e, False

    if target is not None:
      if not self.active:
        self.active, self.cmd = True, a_e2e  # start from where the model is, then firm up smoothly
      self.cmd = float(np.clip(target, self.cmd - JERK * self.dt, self.cmd + RELEASE_JERK * self.dt))
    elif self.active:
      self.cmd += RELEASE_JERK * self.dt  # let go smoothly
      if self.cmd >= a_e2e:
        self.active = False

    if not self.active:
      return a_e2e, False
    self.cmd = max(self.cmd, A_MIN)
    return min(a_e2e, self.cmd), self.sign_stop_at is not None and v_ego < 0.3
