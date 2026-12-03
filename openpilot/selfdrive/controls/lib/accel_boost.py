import numpy as np
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL

# CommaAccelBoost adapts commaai/openpilot 8ca7fef; MVL boost remains selectable.

ACCEL_BOOST_MAX = 0.2
ACCEL_BOOST_RATE = 0.025
ACCEL_BOOST_PER_OVERRIDE = 0.05
ACCEL_BOOST_MIN_SPEED = 10 * CV.MPH_TO_MS


class AccelBoost:
  """Learns extra accel, up to 0.2 m/s^2, from gas presses while the model
  holds back in experimental mode."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.total_boost = 0.0
    self.boost_this_override = 0.0
    self.boost_eligible = False

  def update(self, sm, output_a_target_e2e, output_a_target_mpc, a_cruise):
    enabled = sm['selfdriveState'].enabled
    gas_pressed = sm['carState'].gasPressed
    v_ego = sm['carState'].vEgo
    speed_scale = np.interp(v_ego, [ACCEL_BOOST_MIN_SPEED, 2 * ACCEL_BOOST_MIN_SPEED], [0.0, 1.0])
    boost_scale = speed_scale * np.interp(output_a_target_e2e, [-1.0, -0.5, 5.0], [0.0, 1.0, 1.0], right=0.0)
    model_limited = (sm['selfdriveState'].experimentalMode and
                     output_a_target_e2e + self.total_boost * boost_scale < min(output_a_target_mpc, a_cruise) - 0.1)

    if not enabled or not gas_pressed:
      self.boost_this_override = 0.0
      # Latch eligibility before the override changes the lead plan.
      self.boost_eligible = enabled and model_limited

    if not enabled:
      self.total_boost = 0.0
    elif gas_pressed and self.boost_eligible:
      increase = min(ACCEL_BOOST_RATE * DT_MDL * speed_scale,
                     ACCEL_BOOST_PER_OVERRIDE - self.boost_this_override, ACCEL_BOOST_MAX - self.total_boost)
      self.total_boost += increase
      self.boost_this_override += increase

    return output_a_target_e2e + self.total_boost * boost_scale


CURVE_LAT_ACCEL = [1.5, 2.5]
PLAN_GATE = [-0.5, 1.0]  # m/s the plan runs ahead of holding the current speed: no boost at 0.5 behind, full boost at 1 ahead


def get_accel_boost(personality=log.LongitudinalPersonality.standard):
  # extra accel on top of the model's in m/s^2, and the extra fraction of the model's accel when speeding up
  if personality == log.LongitudinalPersonality.relaxed:
    return 0.0, 0.0
  elif personality == log.LongitudinalPersonality.standard:
    return 0.15, 0.1
  elif personality == log.LongitudinalPersonality.aggressive:
    return 0.3, 0.2
  else:
    raise NotImplementedError("Longitudinal personality not supported")


class CommaAccelBoost:
  """commaai's per-personality boost, when the Comma Acceleration Boost toggle is on."""
  def __init__(self, dt=DT_MDL):
    self.plan_ahead_filter = FirstOrderFilter(0.0, 0.3, dt, initialized=False)  # smooths 1-3 frame blips in the plan
    self.bias_filter = FirstOrderFilter(0.0, 1.0, dt)  # the bias drops at once when the plan slows and comes back over ~1 s
    self.total_boost = 0.0  # last boost added, m/s^2 (published as longitudinalPlan.accelBoost)

  def reset(self):
    self.plan_ahead_filter.initialized = False
    self.bias_filter.x = 0.0
    self.total_boost = 0.0

  def update(self, sm, output_a_target_e2e, output_a_target_mpc=None, a_cruise=None):
    model, car_state = sm['modelV2'], sm['carState']
    v_ego = car_state.vEgo
    curvature = model.action.desiredCurvature
    x, t = np.asarray(model.position.x), np.asarray(model.position.t)
    valid_plan = (x.ndim == 1 and len(x) > 0 and x.shape == t.shape and np.all(np.isfinite(x)) and np.all(np.isfinite(t))
                  and t[-1] > 0.0 and np.all(np.diff(t) > 0.0))
    if (not valid_plan or not np.all(np.isfinite([v_ego, curvature, output_a_target_e2e])) or
        not sm['selfdriveState'].enabled or not sm['selfdriveState'].experimentalMode or
        car_state.gasPressed or car_state.brakePressed or model.action.shouldStop or output_a_target_e2e <= 0.0):
      self.reset()
      return output_a_target_e2e

    bias, gain = get_accel_boost(sm['selfdriveState'].personality)
    plan_ahead = x[-1] / t[-1] - max(v_ego, 1.0)
    self.plan_ahead_filter.update(plan_ahead)
    curve_scale = np.interp(abs(curvature) * v_ego ** 2, CURVE_LAT_ACCEL, [1.0, 0.0])
    gate = np.interp(self.plan_ahead_filter.x, PLAN_GATE, [0.0, 1.0]) * curve_scale
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)
    self.bias_filter.update(bias * gate)
    self.total_boost = float(gate * gain * output_a_target_e2e + self.bias_filter.x)
    return output_a_target_e2e + self.total_boost
