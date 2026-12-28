"""Pure UI + audio road hazard alerts (red light, stop sign, slowing car ahead).

Reuses the tuned round-9 detection signals from Nissan Rogue ICBM without touching any car control,
CAN messages, steering, or cruise-button logic. Designed to be shared identically by both soundd
(20 Hz spoken audio) and HudRenderer (60 Hz on-screen warning graphics) with zero heavy imports.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

# Settings param key (default ON in params_keys.h)
HAZARD_ALERTS_KEY = "HazardVoiceAlerts"
HAZARD_ALERTS_TITLE = "Spoken Road Hazard Alerts"
HAZARD_ALERTS_DESCRIPTION = (
  "Speak short voice alerts and show an on-screen graphic for an upcoming red light / stop, "
  "green light, stop sign, or slowing car ahead. Pure UI and audio only; does not change car control. "
  "Change only while parked."
)
HAZARD_ALERTS_MICI_TITLE = "road hazard alerts"
HAZARD_ALERTS_MICI_DESCRIPTION = (
  "Spoken voice alerts and on-screen icons for red lights, green lights, stop signs, and slowing cars ahead. "
  "UI and audio only. Change while parked."
)

# Positive internal sound/alert IDs (distinct from AudibleAlert enum 0..10; valid uint for NativePlayback)
HAZARD_NONE = 0
HAZARD_RED_LIGHT = 101
HAZARD_STOP_SIGN = 102
HAZARD_CAR_SLOWING = 103
HAZARD_GREEN_LIGHT = 104

HAZARD_ALERT_IDS = (HAZARD_CAR_SLOWING, HAZARD_STOP_SIGN, HAZARD_RED_LIGHT, HAZARD_GREEN_LIGHT)
HAZARD_SOUND_FILES = {
  HAZARD_RED_LIGHT: "hazard_red_light.wav",
  HAZARD_STOP_SIGN: "hazard_stop_sign.wav",
  HAZARD_CAR_SLOWING: "hazard_car_slowing.wav",
  HAZARD_GREEN_LIGHT: "hazard_green_light.wav",
}

# Speed gating (m/s)
MIN_SPEED_MS = 5.0          # ~11 mph: ignore while parked / crawling
RED_LIGHT_MIN_SPEED_MS = 7.5  # ~17 mph: avoid neighborhood slow-turn false alerts
RESET_SPEED_MS = 2.0        # ~4.5 mph: clear active conditions once nearly stopped

# Stop-sign vision detection (matches round-9 StopPlanner thresholds)
STOP_SIGN_CONF = 0.70
STOP_SIGN_WINDOW = 40       # ~2.0 s at 20 Hz
STOP_SIGN_ON_FRAMES = 4
STOP_SIGN_OFF_FRAMES = 1
STOP_SIGN_RELEASE_S = 2.0

# Lead-less model stop / red light ahead (matches round-9 StopPlanner thresholds)
STOP_TIME_S = 8.5
STOP_END_RATIO = 0.35
STOP_END_MS = 4.5
STOP_MAX_YAW = 0.30
STOP_WINDOW = 20            # 1.0 s at 20 Hz
STOP_ON_VOTES = 14
STOP_OFF_VOTES = 6
STOP_RELEASE_S = 1.5
STOP_LEAD_MARGIN_M = 15.0
STOP_LEAD_BRAKE_DIST_M = 100.0
STOP_LEAD_BRAKE_A = -1.0
STOP_WEAK_LEAD_PROB = 0.30
STOP_WEAK_LEAD_DIST_M = 110.0
STOP_EARLY_END_RATIO = 0.70
STOP_EARLY_TIME_S = 11.0
STOP_EARLY_ACCEL = -0.30
STOP_EARLY_MAX_YAW = 0.15
STOP_EARLY_WINDOW = 50      # 2.5 s at 20 Hz
STOP_EARLY_ON_VOTES = 45
STOP_EARLY_OFF_VOTES = 15

# Camera-first slowing / closing car ahead (tightened from round-9 LeadPlanner for voice alerts)
LEAD_PROB = 0.50
LEAD_MAX_DIST_M = 110.0
LEAD_MAX_Y_M = 3.0
LEAD_WINDOW = 10            # 0.5 s at 20 Hz
LEAD_ON_FRAMES = 8
LEAD_OFF_FRAMES = 2
LEAD_CLOSING_MS = 1.5       # closing faster than 1.5 m/s (~3.4 mph) ...
LEAD_BRAKING_CLOSING_MS = 1.0  # ... or 1.0 m/s if lead is actively braking
LEAD_BRAKING_ACCEL = -1.0   # m/s^2
LEAD_TTC_S = 12.0           # reached within 12 s
LEAD_RELEASE_S = 2.0

# Cooldowns, global spacing, and visual display timing
# Green light alert (triggers while stopped at a predicted red light once the model clears to go)
GREEN_LIGHT_MAX_SPEED_MS = 1.0     # <= ~2.2 mph: stationary at light
GREEN_LIGHT_CLEAR_SPEED_MS = 2.0   # > ~4.5 mph: driver started moving -> clear graphic immediately
GREEN_LIGHT_REARM_SPEED_MS = 3.0   # > ~6.7 mph: left intersection -> re-arm for next stop
GREEN_LIGHT_CLOSE_LEAD_M = 20.0    # car stopped right in front -> not at the light line
GREEN_LIGHT_STOP_VEND_MS = 1.5     # model plans to remain stopped
GREEN_LIGHT_STOP_XEND_M = 20.0
GREEN_LIGHT_GO_VEND_MS = 3.5       # model stop cleared -> plans to accelerate forward
GREEN_LIGHT_GO_XEND_M = 25.0
GREEN_LIGHT_GO_ACCEL = -0.1
GREEN_LIGHT_ARM_FRAMES = 10        # 0.5 s at 20 Hz stopped at predicted red light
GREEN_LIGHT_GO_FRAMES = 6          # 0.3 s at 20 Hz sustained green/go plan

COOLDOWN_S = {
  HAZARD_CAR_SLOWING: 12.0,
  HAZARD_STOP_SIGN: 15.0,
  HAZARD_RED_LIGHT: 15.0,
  HAZARD_GREEN_LIGHT: 10.0,
}
GLOBAL_VOICE_GAP_S = 3.0    # minimum gap between any two spoken hazard alerts
VISUAL_MIN_HOLD_S = 3.0     # minimum on-screen display duration
VISUAL_FADE_S = 0.4         # smooth fade-out tail
FRESH_MAX_AGE_S = 1.0


@dataclass(frozen=True)
class HazardState:
  voice_alert: int = HAZARD_NONE
  visual_hazard: int = HAZARD_NONE
  visual_alpha: float = 0.0
  active_hazards: tuple[int, ...] = ()


def read_hazard_alerts_enabled(params) -> bool:
  """Read HazardVoiceAlerts param; defaults to True if unset/unknown."""
  if params is None:
    return True
  try:
    raw = params.get(HAZARD_ALERTS_KEY)
    if raw is None:
      return True
    if isinstance(raw, bool):
      return raw
    return bool(params.get_bool(HAZARD_ALERTS_KEY))
  except Exception:
    return True


def _push(buf: list[bool], value: bool, maxlen: int) -> None:
  buf.append(bool(value))
  if len(buf) > maxlen:
    del buf[0]


def _extract_stop_sign_conf(sm, now_ns: int) -> float:
  try:
    if not _service_fresh(sm, "slcVisionObservation", now_ns):
      return 0.0
    s = sm["slcVisionObservation"].vision.stopSigns
    if str(s.status) != "valid":
      return 0.0
    return max((float(d.confidence) for d in s.detections), default=0.0)
  except Exception:
    return 0.0


def _service_fresh(sm, service: str, now_ns: int) -> bool:
  try:
    if service not in sm.data:
      return False
    recv_frame = getattr(sm, "recv_frame", None)
    if recv_frame is not None and recv_frame.get(service, 0) <= 0:
      return False
    recv_time = getattr(sm, "recv_time", None)
    if recv_time is not None:
      rt = float(recv_time.get(service, 0.0))
      if rt > 0.0:
        # Compare against monotonic seconds if now_ns is monotonic_ns
        age = (now_ns * 1e-9) - rt
        if age > FRESH_MAX_AGE_S:
          return False
    return True
  except Exception:
    return False


class HazardAlertDetector:
  """Stateful detector for red light, stop sign, and slowing lead vehicle alerts.

  Maintains per-hazard voting windows, release hysteresis (must clear before re-arming),
  per-hazard cooldowns, global voice spacing, priority ordering, and smooth visual hold/fade.
  """

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    # Stop sign state
    self._sign_votes: list[bool] = []
    self._sign_active = False
    self._sign_clear_since = 0

    # Red light / model stop state
    self._stop_votes: list[bool] = []
    self._early_votes: list[bool] = []
    self._stop_active = False
    self._stop_clear_since = 0

    # Slowing lead car state
    self._lead_votes: list[bool] = []
    self._lead_active = False
    self._lead_clear_since = 0

    # Green light (stopped-at-light release) state
    self._green_stop_frames = 0
    self._green_go_frames = 0
    self._green_armed = False
    self._green_active = False
    self._green_fired_stop = False
    self._green_sign_seen = False

    # Re-arm latch: once a hazard triggers, it won't re-trigger until it releases
    self._latched: dict[int, bool] = {h: False for h in HAZARD_ALERT_IDS}
    self._last_voiced_ns: dict[int, int] = {h: -10**18 for h in HAZARD_ALERT_IDS}
    self._last_any_voice_ns = -10**18

    # Visual state
    self._visual_hazard = HAZARD_NONE
    self._visual_until_ns = 0

    # SubMaster frame deduplication (keeps 60 Hz UI and 20 Hz soundd identical)
    self._last_model_frame = -1
    self._last_sign_frame = -1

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

  def _eval_lead_slowing(self, v_ego: float, model, lead) -> bool:
    # Prefer camera-first modelV2.leadsV3[0] (works on radarUnavailable cars like 2019 Rogue)
    try:
      leads = list(model.leadsV3) if model is not None else []
      if leads:
        ld = leads[0]
        prob = float(ld.prob)
        x = float(ld.x[0])
        y = float(ld.y[0])
        vl = float(ld.v[0])
        if (math.isfinite(prob) and math.isfinite(x) and math.isfinite(y) and math.isfinite(vl)
            and prob >= LEAD_PROB and 0.0 < x <= LEAD_MAX_DIST_M and abs(y) <= LEAD_MAX_Y_M):
          v_lead = max(vl, 0.0)
          v_pred = v_lead
          lv = list(ld.v)
          if len(lv) > 1 and math.isfinite(float(lv[1])):
            v_pred = max(min(v_lead, float(lv[1])), 0.0)
          dv = v_ego - v_pred
          a_lead = 0.0
          try:
            la = list(ld.a)
            if la and math.isfinite(float(la[0])):
              a_lead = float(la[0])
          except (AttributeError, IndexError, TypeError, ValueError):
            pass
          closing_thresh = LEAD_BRAKING_CLOSING_MS if a_lead < LEAD_BRAKING_ACCEL else LEAD_CLOSING_MS
          return dv > closing_thresh and (x / dv) < LEAD_TTC_S
    except (AttributeError, IndexError, TypeError, ValueError):
      pass

    # Fallback to radarState.leadOne when modelV2.leadsV3 is unavailable
    try:
      if lead is not None and bool(lead.present) and float(lead.modelProb) >= LEAD_PROB:
        x = float(lead.dRel)
        v_rel = float(lead.vRel)
        a_lead = float(getattr(lead, "aLeadK", 0.0))
        if math.isfinite(x) and math.isfinite(v_rel) and 0.0 < x <= LEAD_MAX_DIST_M:
          dv = -v_rel
          closing_thresh = LEAD_BRAKING_CLOSING_MS if a_lead < LEAD_BRAKING_ACCEL else LEAD_CLOSING_MS
          return dv > closing_thresh and (x / dv) < LEAD_TTC_S
    except (AttributeError, TypeError, ValueError):
      pass
    return False

  @staticmethod
  def _close_lead(model, lead) -> bool:
    try:
      leads = list(model.leadsV3) if model is not None else []
      if leads:
        p, x = float(leads[0].prob), float(leads[0].x[0])
        if math.isfinite(p) and math.isfinite(x) and p >= LEAD_PROB and 0.0 < x < GREEN_LIGHT_CLOSE_LEAD_M:
          return True
    except (AttributeError, IndexError, TypeError, ValueError):
      pass
    try:
      if lead is not None and bool(lead.present) and float(lead.modelProb) >= LEAD_PROB:
        d = float(lead.dRel)
        if math.isfinite(d) and 0.0 < d < GREEN_LIGHT_CLOSE_LEAD_M:
          return True
    except (AttributeError, TypeError, ValueError):
      pass
    return False

  def _eval_green_light_model(self, model, lead) -> tuple[bool, bool]:
    """Returns (model_stopped_at_light, model_go) while stationary."""
    if model is None or self._close_lead(model, lead):
      return False, False
    try:
      vx = list(model.velocity.x)
      px = list(model.position.x)
      if len(vx) < 2 or len(px) != len(vx):
        return False, False
      vend, xend = float(vx[-1]), float(px[-1])
      if not (math.isfinite(vend) and math.isfinite(xend)):
        return False, False
      stopped = vend <= GREEN_LIGHT_STOP_VEND_MS and xend <= GREEN_LIGHT_STOP_XEND_M
      accel_ok = True
      try:
        a = float(model.action.desiredAcceleration)
        if math.isfinite(a):
          accel_ok = a >= GREEN_LIGHT_GO_ACCEL
      except (AttributeError, TypeError, ValueError):
        pass
      go = vend >= GREEN_LIGHT_GO_VEND_MS and xend >= GREEN_LIGHT_GO_XEND_M and accel_ok
      return stopped, go
    except (AttributeError, IndexError, TypeError, ValueError):
      return False, False

  def _eval_model_stop(self, v_ego: float, model, lead) -> tuple[bool, bool]:
    if model is None or v_ego < RED_LIGHT_MIN_SPEED_MS:
      return False, False
    try:
      vx = list(model.velocity.x)
      px = list(model.position.x)
      yaw = list(model.orientation.z)
      if len(vx) < 2 or len(px) != len(vx) or len(yaw) != len(vx):
        return False, False
      v0, vend, xend = float(vx[0]), float(vx[-1]), float(px[-1])
      if not (math.isfinite(v0) and math.isfinite(vend) and math.isfinite(xend)) or v0 <= 1.0:
        return False, False
      lead_ok = lead is not None and bool(lead.present) and float(lead.modelProb) > 0.5
      lead_near = lead_ok and float(lead.dRel) < xend + STOP_LEAD_MARGIN_M
      lead_braking = (
        lead_ok and float(lead.dRel) < STOP_LEAD_BRAKE_DIST_M
        and float(getattr(lead, "aLeadK", 0.0)) < STOP_LEAD_BRAKE_A
      )
      if lead_near or lead_braking or self._weak_lead(model):
        return False, False
      yaw_end = abs(float(yaw[-1]))
      cond = xend < STOP_TIME_S * v0 and vend <= max(STOP_END_MS, STOP_END_RATIO * v0) and yaw_end < STOP_MAX_YAW
      early = (
        xend < STOP_EARLY_TIME_S * v0
        and vend <= max(STOP_END_MS, STOP_EARLY_END_RATIO * v0)
        and yaw_end < STOP_EARLY_MAX_YAW
        and self._wants_brake(model)
      )
      return cond, early
    except (AttributeError, IndexError, TypeError, ValueError):
      return False, False

  def _update_green_light(
    self,
    v_ego: float,
    model,
    lead,
    sign_conf: float,
    ok: bool,
    step_model: bool,
    gas_pressed: bool,
    in_drive: bool,
  ) -> None:
    if not ok or not math.isfinite(v_ego) or not in_drive:
      self._green_stop_frames = 0
      self._green_go_frames = 0
      self._green_armed = False
      self._green_active = False
      if not in_drive:
        self._green_fired_stop = False
        self._green_sign_seen = False
        self._latched[HAZARD_GREEN_LIGHT] = False
      return

    # Driver started moving -> clear green light visual/state immediately
    if gas_pressed or v_ego > GREEN_LIGHT_CLEAR_SPEED_MS:
      self._green_stop_frames = 0
      self._green_go_frames = 0
      self._green_armed = False
      self._green_active = False
      if self._visual_hazard == HAZARD_GREEN_LIGHT:
        self._visual_hazard = HAZARD_NONE
        self._visual_until_ns = 0
      if v_ego >= GREEN_LIGHT_REARM_SPEED_MS:
        self._green_fired_stop = False
        self._green_sign_seen = False
        self._latched[HAZARD_GREEN_LIGHT] = False
      return

    # Track whether a stop sign was present while approaching/stopping (stop signs never turn green)
    if (math.isfinite(sign_conf) and sign_conf >= STOP_SIGN_CONF) or self._sign_active:
      self._green_sign_seen = True

    stationary = v_ego <= GREEN_LIGHT_MAX_SPEED_MS and not gas_pressed
    if not stationary or self._green_fired_stop or self._green_sign_seen:
      self._green_stop_frames = 0
      self._green_go_frames = 0
      self._green_armed = False
      return

    if not step_model:
      return

    model_stopped, model_go = self._eval_green_light_model(model, lead)
    if not self._green_armed:
      if model_stopped:
        self._green_stop_frames += 1
        if self._green_stop_frames >= GREEN_LIGHT_ARM_FRAMES:
          self._green_armed = True
          self._green_go_frames = 0
      else:
        self._green_stop_frames = 0
    else:
      if model_go:
        self._green_go_frames += 1
        if self._green_go_frames >= GREEN_LIGHT_GO_FRAMES:
          self._green_active = True
          self._green_fired_stop = True
          self._green_armed = False
      elif model_stopped:
        self._green_go_frames = 0
      elif self._close_lead(model, lead):
        self._green_armed = False
        self._green_stop_frames = 0
        self._green_go_frames = 0

  def _update_votes(
    self,
    v_ego: float,
    model,
    lead,
    sign_conf: float,
    now_ns: int,
    ok: bool,
    step_model: bool = True,
    step_sign: bool = True,
    gas_pressed: bool = False,
    in_drive: bool = True,
  ) -> None:
    self._update_green_light(v_ego, model, lead, sign_conf, ok, step_model, gas_pressed, in_drive)

    if not ok or not math.isfinite(v_ego) or v_ego < RESET_SPEED_MS:
      self._sign_votes.clear()
      self._stop_votes.clear()
      self._early_votes.clear()
      self._lead_votes.clear()
      self._sign_active = False
      self._stop_active = False
      self._lead_active = False
      self._sign_clear_since = 0
      self._stop_clear_since = 0
      self._lead_clear_since = 0
      for h in (HAZARD_CAR_SLOWING, HAZARD_STOP_SIGN, HAZARD_RED_LIGHT):
        self._latched[h] = False
      return

    # 1. Stop sign voting
    if step_sign:
      sc = float(sign_conf) if math.isfinite(sign_conf) else 0.0
      _push(self._sign_votes, v_ego >= MIN_SPEED_MS and sc >= STOP_SIGN_CONF, STOP_SIGN_WINDOW)
    sign_n = sum(self._sign_votes)
    if not self._sign_active and sign_n >= STOP_SIGN_ON_FRAMES and v_ego >= MIN_SPEED_MS:
      self._sign_active = True
      self._sign_clear_since = 0
    elif self._sign_active and sign_n <= STOP_SIGN_OFF_FRAMES:
      self._sign_clear_since = self._sign_clear_since or now_ns
      if now_ns - self._sign_clear_since >= int(STOP_SIGN_RELEASE_S * 1e9):
        self._sign_active = False
        self._sign_clear_since = 0
        self._latched[HAZARD_STOP_SIGN] = False
    elif self._sign_active:
      self._sign_clear_since = 0

    # 2. Model stop / red light & slowing lead voting (at model cadence)
    if step_model:
      cond, early = self._eval_model_stop(v_ego, model, lead)
      _push(self._stop_votes, cond, STOP_WINDOW)
      _push(self._early_votes, early, STOP_EARLY_WINDOW)

      lead_closing = v_ego >= MIN_SPEED_MS and self._eval_lead_slowing(v_ego, model, lead)
      _push(self._lead_votes, lead_closing, LEAD_WINDOW)

    stop_n = sum(self._stop_votes)
    early_n = sum(self._early_votes)
    if not self._stop_active and v_ego >= RED_LIGHT_MIN_SPEED_MS and (
      stop_n >= STOP_ON_VOTES or early_n >= STOP_EARLY_ON_VOTES
    ):
      self._stop_active = True
      self._stop_clear_since = 0
    elif self._stop_active and stop_n <= STOP_OFF_VOTES and early_n <= STOP_EARLY_OFF_VOTES:
      self._stop_clear_since = self._stop_clear_since or now_ns
      if now_ns - self._stop_clear_since >= int(STOP_RELEASE_S * 1e9):
        self._stop_active = False
        self._stop_clear_since = 0
        self._latched[HAZARD_RED_LIGHT] = False
    elif self._stop_active:
      self._stop_clear_since = 0

    lead_n = sum(self._lead_votes)
    if not self._lead_active and lead_n >= LEAD_ON_FRAMES and v_ego >= MIN_SPEED_MS:
      self._lead_active = True
      self._lead_clear_since = 0
    elif self._lead_active and lead_n <= LEAD_OFF_FRAMES:
      self._lead_clear_since = self._lead_clear_since or now_ns
      if now_ns - self._lead_clear_since >= int(LEAD_RELEASE_S * 1e9):
        self._lead_active = False
        self._lead_clear_since = 0
        self._latched[HAZARD_CAR_SLOWING] = False
    elif self._lead_active:
      self._lead_clear_since = 0

  def _finalize_state(self, now_ns: int, enabled: bool) -> HazardState:
    if not enabled:
      self._visual_hazard = HAZARD_NONE
      self._visual_until_ns = 0
      return HazardState()

    # Priority order: CAR_SLOWING > STOP_SIGN > RED_LIGHT
    # Disambiguate: when a vision stop sign is active, do not also classify the model stop as a red light.
    active: list[int] = []
    if self._lead_active:
      active.append(HAZARD_CAR_SLOWING)
    if self._sign_active:
      active.append(HAZARD_STOP_SIGN)
    if self._stop_active and not self._sign_active:
      active.append(HAZARD_RED_LIGHT)
    if self._green_active:
      active.append(HAZARD_GREEN_LIGHT)

    voice_alert = HAZARD_NONE
    global_ok = (now_ns - self._last_any_voice_ns) >= int(GLOBAL_VOICE_GAP_S * 1e9)
    for h in active:
      if self._latched[h]:
        continue
      cd_ns = int(COOLDOWN_S[h] * 1e9)
      if global_ok and (now_ns - self._last_voiced_ns[h]) >= cd_ns:
        voice_alert = h
        self._latched[h] = True
        self._last_voiced_ns[h] = now_ns
        self._last_any_voice_ns = now_ns
        break

    # Visual overlay: show highest-priority active hazard immediately, or hold current for VISUAL_MIN_HOLD_S
    hold_ns = int(VISUAL_MIN_HOLD_S * 1e9)
    fade_ns = int(VISUAL_FADE_S * 1e9)
    if active:
      top = active[0]
      if top != self._visual_hazard:
        self._visual_hazard = top
        self._visual_until_ns = now_ns + hold_ns
      else:
        self._visual_until_ns = max(self._visual_until_ns, now_ns + fade_ns)

    visual_hazard = HAZARD_NONE
    visual_alpha = 0.0
    if self._visual_hazard != HAZARD_NONE:
      remaining = self._visual_until_ns - now_ns
      if remaining > 0:
        visual_hazard = self._visual_hazard
        visual_alpha = 1.0 if remaining >= fade_ns else max(0.0, min(1.0, remaining / fade_ns))
      else:
        self._visual_hazard = HAZARD_NONE
        self._visual_until_ns = 0

    return HazardState(
      voice_alert=voice_alert,
      visual_hazard=visual_hazard,
      visual_alpha=visual_alpha,
      active_hazards=tuple(active),
    )

  def update(
    self,
    v_ego: float,
    model,
    lead,
    sign_conf: float,
    now_ns: int,
    ok: bool = True,
    enabled: bool = True,
    gas_pressed: bool = False,
    in_drive: bool = True,
  ) -> HazardState:
    if not enabled:
      self.reset()
      return HazardState()
    self._update_votes(
      v_ego, model, lead, sign_conf, now_ns,
      ok=ok, step_model=True, step_sign=True, gas_pressed=gas_pressed, in_drive=in_drive,
    )
    return self._finalize_state(now_ns, enabled=True)

  def update_from_sm(self, sm, now_ns: int, enabled: bool = True) -> HazardState:
    """Read carState, modelV2, radarState, and slcVisionObservation from a SubMaster safely."""
    if not enabled:
      self.reset()
      return HazardState()
    try:
      car_ok = _service_fresh(sm, "carState", now_ns)
      model_ok = _service_fresh(sm, "modelV2", now_ns)
      if not car_ok:
        self._update_votes(0.0, None, None, 0.0, now_ns, ok=False)
        return self._finalize_state(now_ns, enabled=True)

      car_state = sm["carState"]
      v_ego = float(car_state.vEgo)
      gas_pressed = bool(getattr(car_state, "gasPressed", False))
      gear = str(getattr(car_state, "gearShifter", "drive"))
      in_drive = gear not in ("park", "reverse", "neutral")
      model = sm["modelV2"] if model_ok else None
      radar_ok = _service_fresh(sm, "radarState", now_ns)
      lead = sm["radarState"].leadOne if radar_ok else None
      sign_conf = _extract_stop_sign_conf(sm, now_ns)

      recv_frame = getattr(sm, "recv_frame", None)
      if recv_frame is not None:
        m_frame = int(recv_frame.get("modelV2", 0))
        s_frame = int(recv_frame.get("slcVisionObservation", 0))
        step_model = model_ok and m_frame != self._last_model_frame
        # Step sign votes on new sign frames OR at model cadence when no sign frame arrived so stale votes decay
        step_sign = (s_frame != self._last_sign_frame) or step_model
        if step_model:
          self._last_model_frame = m_frame
        if s_frame != self._last_sign_frame:
          self._last_sign_frame = s_frame
      else:
        step_model = model_ok
        step_sign = True

      self._update_votes(
        v_ego, model, lead, sign_conf, now_ns,
        ok=car_ok and (model_ok or sign_conf > 0.0),
        step_model=step_model,
        step_sign=step_sign,
        gas_pressed=gas_pressed,
        in_drive=in_drive,
      )
      return self._finalize_state(now_ns, enabled=True)
    except Exception:
      return self._finalize_state(now_ns, enabled=True)
