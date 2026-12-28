"""Extra set-speed targets for the Rogue cruise-button control (card side), all opt-in, Active only.

Each planner returns a target in the car's own speed scale (display mph, same as the set speed) or
inf for "no limit from me". The runtime takes min() with the curve target; the opendbc controller
still owns every tap and every rule (never above the driver's speed, never below 20 mph, yields to
any pedal/button, verifies each tap). None of these can stop the car or brake harder than stock
ProPILOT does for a lowered set speed; stock radar following and AEB stay in charge.

Speeds: v_true = carState.vEgo * speed_scale (SpeedScale below). The model and the set speed are on
that scale; vEgo on this car reads ~12% low.
"""
import math

MS_TO_MPH = 2.2369362920544
PLAN_DECEL = 0.6
BASE_REACTION_S = 0.8
UP_MPH_S = 2.0
DOWN_MPH_S = 10.0


# ---------------------------------------------------------------- speed scale
SCALE_MIN, SCALE_MAX = 1.0, 1.2
SCALE_MIN_SPEED = 8.0          # m/s vEgo
SCALE_TAU_S = 20.0
SCALE_WARMUP_S = 10.0          # samples needed before the learned scale is used


class SpeedScale:
  """Learns car-scale speed / vEgo from the model's own speed estimate (modelV2.velocity.x[0]).
  Logs: 1.13-1.15 on every drive, matching ProPILOT holding vEgo at ~0.877 x its set speed."""

  def __init__(self):
    self.ratio = 1.0
    self.samples_s = 0.0

  @property
  def scale(self) -> float:
    return min(max(self.ratio, SCALE_MIN), SCALE_MAX) if self.samples_s >= SCALE_WARMUP_S else 1.0

  def update(self, v_ego: float, model_v0: float, dt: float) -> float:
    if v_ego >= SCALE_MIN_SPEED and math.isfinite(model_v0) and 0.85 <= model_v0 / v_ego <= 1.35 and 0 < dt <= 0.2:
      self.ratio += (model_v0 / v_ego - self.ratio) * min(dt / SCALE_TAU_S, 1.0)
      self.samples_s += dt
    return self.scale


def _slew(cur: float, raw: float, dt: float, cap: float) -> float:
  """Fast down / slow up; inf (no target) once at or above cap."""
  if not math.isfinite(raw) and not math.isfinite(cur):
    return math.inf
  if not math.isfinite(cur):
    cur = cap
  if raw < cur:
    cur = max(raw, cur - DOWN_MPH_S * dt)
  else:
    cur = min(raw, cur + UP_MPH_S * dt)
  return math.inf if cur >= cap - 0.01 else cur


# ---------------------------------------------------------------- posted speed limit
LIMIT_FRESH_NS = 1_000_000_000
LIMIT_HOLD_S = 4.0             # vision readings flicker valid/stale about once a second
LIMIT_CONFIRM_S = 1.0          # a new value must be read for this long (no other value in between)
LIMIT_MIN_MPH, LIMIT_MAX_MPH = 15, 85
LIMIT_SOURCES = ("vision", "map", "dashboard", "online")


class LimitPlanner:
  """Posted speed limit from StarPilot's slcState (only 'valid' observations, fresh, a plausible
  US limit, confirmed for a second). Unknown / stale for LIMIT_HOLD_S -> no target."""

  def __init__(self, offset_mph: int = 0):
    self.offset = int(offset_mph)
    self.limit = 0
    self.last_valid_ns = 0
    self.cand = 0
    self.cand_since = 0
    self.source = ""
    self.target_mph = math.inf
    self.last_ns = 0
    self.overridden = 0           # limit value the driver overrode (RES/SET up); ignored until it changes

  def override(self) -> None:
    if self.limit:
      self.overridden = self.limit
      self.target_mph = math.inf

  def update(self, slc, slc_ok: bool, now: int, v: float) -> float:
    dt = max(0.0, min((now - self.last_ns) * 1e-9, 0.1)) if self.last_ns else 0.0
    self.last_ns = now
    if slc_ok and slc is not None and str(slc.observationKind) == "valid" and str(slc.source) in LIMIT_SOURCES:
      lim_f = float(slc.speedLimit) * MS_TO_MPH
      lim = int(round(lim_f)) if math.isfinite(lim_f) else 0
      if LIMIT_MIN_MPH <= lim <= LIMIT_MAX_MPH and lim % 5 == 0 and abs(lim_f - lim) < 0.3:
        if lim != self.cand:
          self.cand, self.cand_since = lim, now
        if lim == self.limit:
          self.last_valid_ns = now
        elif now - self.cand_since >= LIMIT_CONFIRM_S * 1e9:
          self.limit, self.last_valid_ns, self.source = lim, now, str(slc.source)
    if self.limit and now - self.last_valid_ns > LIMIT_HOLD_S * 1e9:
      self.limit = 0
    if self.overridden and self.limit and self.limit != self.overridden:
      self.overridden = 0         # a new posted limit: act again
    if self.overridden and self.limit == self.overridden:
      self.target_mph = math.inf
      return math.inf
    raw = float(self.limit + self.offset) if self.limit else math.inf
    cap = v * MS_TO_MPH + 5.0
    if not math.isfinite(raw) and math.isfinite(self.target_mph):
      raw = cap  # limit gone: climb back slowly
    if math.isfinite(raw) and raw >= cap - 0.01 and not math.isfinite(self.target_mph):
      return math.inf
    self.target_mph = _slew(self.target_mph, raw, dt, cap)
    return self.target_mph


# ---------------------------------------------------------------- red light / stop ahead
# There is no traffic-light detector anywhere in this pipeline: a "red light" is the driving model's own
# plan to stop (e2e). Stop signs also have StarPilot's vision box detector (slcVisionObservation.stopSigns).
STOP_MIN_SPEED = 9.0           # m/s (20 mph): below that the 20 mph floor makes this moot
STOP_TIME_S = 8.5              # model plan shorter than v * this (was 7.7: 8.5 also keeps a stop that is planned a bit late)
STOP_END_RATIO = 0.35          # model plans to end below 35% of its current speed ...
STOP_END_MS = 4.5              # ... or below this
STOP_SIGN_END_RATIO = 0.6      # with a confirmed stop sign the plan only has to slow this much
STOP_MAX_YAW = 0.3             # rad over the plan: more is a turn/curve (curve target owns it)
STOP_WINDOW = 14               # model frames (0.7 s) of voting; still rejects single-frame flickers
STOP_ON_VOTES = 10             # ~71% of the window (0.5 s sustained stop plan for faster engagement)
STOP_OFF_VOTES = 4             # <= 29% of the window ...
STOP_RELEASE_S = 1.5           # ... for this long to let go (hysteresis)
STOP_LEAD_MARGIN_M = 15.0
STOP_LEAD_BRAKE_DIST_M = 100.0  # a car ahead this close that is braking: its stop, not a light
STOP_LEAD_BRAKE_A = -1.0
STOP_WEAK_LEAD_PROB = 0.3      # a faint camera car this close (modelV2 lead, below radarState's 0.5) is a car stop, not a light
STOP_WEAK_LEAD_DIST_M = 110.0
STOP_SIGN_CONF = 0.70          # StarPilot stop-sign detector confidence ...
STOP_SIGN_FRAMES = 4           # ... in this many of the last SIGN_WINDOW frames (logos/yield flash once)
STOP_SIGN_WINDOW = 40          # 2 s
# Early stage: the model starts planning a slow-down (end below 70% of speed) and wants to brake
# (action.desiredAcceleration) a few seconds before its plan shows the full stop. Sustained 2.25 of 2.5 s
# it lowers the set speed gently toward the plan's end speed; the full stop target takes over when it shows.
STOP_EARLY_END_RATIO = 0.7
STOP_EARLY_TIME_S = 11.0
STOP_EARLY_ACCEL = -0.3        # m/s^2 modelV2.action.desiredAcceleration
STOP_EARLY_MAX_YAW = 0.15      # straighter than the full stage: a slow-down before a bend is the curve target's job
STOP_EARLY_WINDOW = 30         # 1.5 s (was 2.5 s: start easing off ~1 s earlier for red lights)
STOP_EARLY_ON_VOTES = 24       # 80% of 1.5 s (~1.2 s sustained braking plan)
STOP_EARLY_OFF_VOTES = 9
STOP_EARLY_MARGIN_MPH = 2.0    # early target = plan end speed + this (was 5.0: drop closer to end speed)


class StopPlanner:
  """Lead-less model stop (red light / stop sign ahead): the driving model plans to come to (near) a
  stop within its horizon with no car in front, confirmed over several frames. Lowers the set speed early
  so ProPILOT eases off; it cannot stop the car (20 mph floor) - the driver brakes."""

  def __init__(self):
    self.active = False
    self.votes: list[bool] = []
    self.early: list[bool] = []
    self.signs: list[bool] = []
    self.clear_since = 0
    self.target_mph = math.inf
    self.suppressed = False       # driver override: wait until this stop has cleared

  def override(self, now: int) -> None:
    if self.active or any(self.votes) or sum(self.early) > STOP_EARLY_OFF_VOTES:
      self.suppressed = True
    self.active, self.target_mph = False, math.inf
    self.votes, self.early = [], []

  @staticmethod
  def _push(buf: list, x: bool, n: int) -> None:
    buf.append(bool(x))
    if len(buf) > n:
      del buf[0]

  def update(self, v: float, model, lead, now: int, ok: bool, sign_conf: float = 0.0) -> float:
    cond = early = False
    d_stop = math.inf
    vend = math.inf
    sc = float(sign_conf) if math.isfinite(sign_conf) else 0.0
    self._push(self.signs, ok and sc >= STOP_SIGN_CONF, STOP_SIGN_WINDOW)
    sign = sum(self.signs) >= STOP_SIGN_FRAMES
    if ok and model is not None and v >= STOP_MIN_SPEED:
      vx = list(model.velocity.x)
      px = list(model.position.x)
      yaw = list(model.orientation.z)
      if len(vx) >= 2 and len(px) == len(vx) and len(yaw) == len(vx):
        v0, vend, xend = float(vx[0]), float(vx[-1]), float(px[-1])
        i = next((k for k, s in enumerate(vx) if s < 1.5), len(vx) - 1)
        d_stop = float(px[i])
        lead_ok = lead is not None and bool(lead.present) and float(lead.modelProb) > 0.5
        lead_near = lead_ok and float(lead.dRel) < xend + STOP_LEAD_MARGIN_M
        lead_braking = lead_ok and float(lead.dRel) < STOP_LEAD_BRAKE_DIST_M and float(getattr(lead, "aLeadK", 0.0)) < STOP_LEAD_BRAKE_A
        weak_lead = self._weak_lead(model)
        free = math.isfinite(v0) and v0 > 1.0 and not lead_near and not lead_braking and not weak_lead
        end_ok = vend <= max(STOP_END_MS, (STOP_SIGN_END_RATIO if sign else STOP_END_RATIO) * v0)
        cond = free and xend < STOP_TIME_S * v0 and end_ok and abs(float(yaw[-1])) < STOP_MAX_YAW
        early = (free and xend < STOP_EARLY_TIME_S * v0 and vend <= max(STOP_END_MS, STOP_EARLY_END_RATIO * v0)
                 and abs(float(yaw[-1])) < STOP_EARLY_MAX_YAW and self._wants_brake(model))
    self._push(self.votes, cond, STOP_WINDOW)
    self._push(self.early, early, STOP_EARLY_WINDOW)
    n, ne = sum(self.votes), sum(self.early)
    if self.suppressed:
      if n > STOP_OFF_VOTES or ne > STOP_EARLY_OFF_VOTES:
        self.clear_since = 0
        return math.inf
      self.clear_since = self.clear_since or now
      if now - self.clear_since < STOP_RELEASE_S * 1e9:
        return math.inf
      self.suppressed, self.clear_since = False, 0
    if not ok or v < STOP_MIN_SPEED * 0.5:
      self.active, self.target_mph, self.clear_since = False, math.inf, 0
    elif not self.active and (n >= STOP_ON_VOTES or ne >= STOP_EARLY_ON_VOTES):
      self.active, self.clear_since = True, 0
    elif self.active and n <= STOP_OFF_VOTES and ne <= STOP_EARLY_OFF_VOTES:
      self.clear_since = self.clear_since or now
      if now - self.clear_since >= STOP_RELEASE_S * 1e9:
        self.active, self.target_mph, self.clear_since = False, math.inf, 0
    elif self.active:
      self.clear_since = 0
    if self.active and (cond or early):
      if cond:
        raw = math.sqrt(2.0 * PLAN_DECEL * max(d_stop - v * BASE_REACTION_S - 5.0, 0.0)) * MS_TO_MPH
      else:  # early stage: ease toward the plan's own end speed; the stop target takes over once it shows
        raw = max(vend, 0.0) * MS_TO_MPH + STOP_EARLY_MARGIN_MPH
      self.target_mph = min(self.target_mph, max(raw, self.target_mph - DOWN_MPH_S * 0.05)) if math.isfinite(self.target_mph) \
        else max(raw, v * MS_TO_MPH - 2.0)
    return self.target_mph if self.active else math.inf

  @staticmethod
  def _weak_lead(model) -> bool:
    try:
      leads = list(model.leadsV3)
      if not leads:
        return False
      p, x = float(leads[0].prob), float(leads[0].x[0])
      return math.isfinite(p) and math.isfinite(x) and p > STOP_WEAK_LEAD_PROB and 0.0 < x < STOP_WEAK_LEAD_DIST_M
    except (AttributeError, IndexError, TypeError, ValueError):
      return False

  @staticmethod
  def _wants_brake(model) -> bool:
    try:
      a = float(model.action.desiredAcceleration)
      return math.isfinite(a) and a < STOP_EARLY_ACCEL
    except (AttributeError, TypeError, ValueError):
      return False


# ---------------------------------------------------------------- camera-first car ahead
# radarUnavailable on this car: openpilot never sees ProPILOT's radar, and radarState leads are the vision
# model's own. This planner reads the vision lead (modelV2.leadsV3[0]) directly and, once it is confirmed
# over several frames and closing in, lowers the set speed toward the lead's speed with SET- taps before
# ProPILOT reacts. Once ProPILOT is slowing on its own it stops lowering (no fighting its following);
# when the lead is gone or no longer closing the target ends and the controller taps RES+ back up.
LEAD_PROB = 0.5
LEAD_MAX_DIST_M = 110.0        # camera lead detection is reliable to about here
LEAD_WINDOW = 10               # model frames (0.5 s)
LEAD_ON_FRAMES = 8             # confirmed in >= 8 of 10 (round 9: 6 let 0.3 s noise bursts through while following)
LEAD_CLOSING_MS = 1.0          # closing faster than this (against the lead's speed now or its predicted speed in 2 s, whichever is lower) ...
LEAD_TTC_S = 25.0              # ... and reached within this long (recall first: Erik prefers an extra slow-down to a miss)
LEAD_MARGIN_MPH = 2.0          # target = lead speed + this (ProPILOT follows from there)
LEAD_PP_DECEL = -0.5           # aEgo: ProPILOT is slowing on its own -> hand off, stop lowering
LEAD_RELEASE_S = 2.0           # not confirmed / not closing this long -> target ends
LEAD_MAX_Y_M = 3.0             # |lateral offset| beyond this is a car in another lane (or a mis-detection), not our lead


class LeadPlanner:
  def __init__(self):
    self.votes: list[bool] = []
    self.active = False
    self.target_mph = math.inf
    self.clear_since = 0
    self.suppressed = False
    self.handoff = False

  def override(self) -> None:
    if self.active:
      self.suppressed = True
    self.active, self.target_mph, self.handoff = False, math.inf, False

  def update(self, v: float, a_ego: float, model, now: int, ok: bool) -> float:
    seen = closing = False
    v_lead = math.inf
    try:
      leads = list(model.leadsV3) if ok and model is not None else []
      if leads:
        ld = leads[0]
        prob, x, y, vl = float(ld.prob), float(ld.x[0]), float(ld.y[0]), float(ld.v[0])
        if (math.isfinite(prob) and math.isfinite(x) and math.isfinite(y) and math.isfinite(vl) and prob >= LEAD_PROB
            and 0.0 < x <= LEAD_MAX_DIST_M and abs(y) <= LEAD_MAX_Y_M):
          seen = True
          v_lead = max(vl, 0.0)
          # The model also predicts the lead's speed 2 s out (leadsV3.t = 0, 2, 4, ... s): a lead that is
          # about to brake counts as closing a little before the gap starts to shrink.
          v_pred = v_lead
          lv = list(ld.v)
          if len(lv) > 1 and math.isfinite(float(lv[1])):
            v_pred = max(min(v_lead, float(lv[1])), 0.0)
          dv = v - v_pred
          closing = dv > LEAD_CLOSING_MS and x / dv < LEAD_TTC_S
    except (AttributeError, IndexError, TypeError, ValueError):
      seen = closing = False
    self.votes.append(seen and closing)
    if len(self.votes) > LEAD_WINDOW:
      del self.votes[0]
    confirmed = sum(self.votes) >= LEAD_ON_FRAMES
    if self.suppressed:
      if confirmed:
        self.clear_since = 0
        return math.inf
      self.clear_since = self.clear_since or now
      if now - self.clear_since < LEAD_RELEASE_S * 1e9:
        return math.inf
      self.suppressed, self.clear_since = False, 0
    if not ok or v < STOP_MIN_SPEED * 0.5:
      self.active, self.target_mph, self.handoff, self.clear_since = False, math.inf, False, 0
      return math.inf
    if confirmed:
      self.clear_since = 0
      if not self.active:
        self.active, self.handoff = True, False
        self.target_mph = v * MS_TO_MPH - 2.0  # start just under actual speed
      if math.isfinite(a_ego) and a_ego < LEAD_PP_DECEL:
        self.handoff = True  # ProPILOT is on it: hold where we are, do not stack more SET- on its braking
      if not self.handoff:
        goal = max(v_lead * MS_TO_MPH + LEAD_MARGIN_MPH, 0.0)
        self.target_mph = max(goal, self.target_mph - DOWN_MPH_S * 0.05)
    elif self.active:
      self.clear_since = self.clear_since or now
      if now - self.clear_since >= LEAD_RELEASE_S * 1e9:
        self.active, self.target_mph, self.handoff, self.clear_since = False, math.inf, False, 0
    return self.target_mph if self.active else math.inf


# ---------------------------------------------------------------- hold RES+ while slowing ahead
HOLD_PLAN_RATIO = 0.7          # model plans to end below 70% of its current speed (1 s mean) ...
HOLD_PLAN_WINDOW = 20          # ... over this many model frames (20 Hz -> 1 s; single frames flicker)
HOLD_DECEL = -0.5              # m/s^2 carState.aEgo: ProPILOT is braking
HOLD_LEAD_DIST_M = 60.0        # a car ahead this close ...
HOLD_LEAD_CLOSING_MS = -1.5    # ... closing faster than this (radarState vRel, vision: noisy) ...
HOLD_LEAD_TTC_S = 6.0          # ... and reached within this long (following at 55 m, -1 m/s is not "closing in")
HOLD_LEAD_PROB = 0.5
HOLD_RELEASE_S = 1.5           # all clear this long -> RES+ allowed again


class HoldPlanner:
  """No RES+ while the car is slowing for something ahead (drive 5: a curve / limit target ending on
  the approach to a red light and behind a stopping car raised the set speed 14 mph each time).
  Only ever blocks taps up; it never asks for a lower set speed."""

  def __init__(self):
    self.ends: list[float] = []
    self.starts: list[float] = []
    self.hold = False
    self.clear_since = 0
    self.reason = ""

  def observe_model(self, model) -> None:
    vx = list(model.velocity.x)
    if len(vx) >= 2 and math.isfinite(float(vx[0])) and math.isfinite(float(vx[-1])):
      self.starts.append(float(vx[0]))
      self.ends.append(float(vx[-1]))
      del self.starts[:-HOLD_PLAN_WINDOW], self.ends[:-HOLD_PLAN_WINDOW]

  def update(self, now: int, a_ego: float, model_ok: bool, lead) -> bool:
    if not model_ok:
      self.starts.clear()
      self.ends.clear()
    plan = (len(self.ends) >= HOLD_PLAN_WINDOW // 2 and sum(self.starts) > 1.0 and
            sum(self.ends) < HOLD_PLAN_RATIO * sum(self.starts))
    braking = math.isfinite(a_ego) and a_ego < HOLD_DECEL
    closing = (lead is not None and bool(lead.present) and float(lead.modelProb) > HOLD_LEAD_PROB and
               float(lead.dRel) < HOLD_LEAD_DIST_M and float(lead.vRel) < HOLD_LEAD_CLOSING_MS and
               float(lead.dRel) < -float(lead.vRel) * HOLD_LEAD_TTC_S)
    if plan or braking or closing:
      self.hold, self.clear_since = True, 0
      self.reason = "plan" if plan else ("braking" if braking else "lead")
    elif self.hold:
      self.clear_since = self.clear_since or now
      if now - self.clear_since >= HOLD_RELEASE_S * 1e9:
        self.hold, self.clear_since, self.reason = False, 0, ""
    return self.hold
