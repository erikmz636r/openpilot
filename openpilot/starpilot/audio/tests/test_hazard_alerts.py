"""Unit tests for spoken road hazard alerts (red light, stop sign, slowing car ahead)."""
from __future__ import annotations

import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from openpilot.starpilot.audio.hazard_alerts import (
  COOLDOWN_S,
  GLOBAL_VOICE_GAP_S,
  HAZARD_ALERT_IDS,
  HAZARD_ALERTS_KEY,
  GREEN_LIGHT_ARM_FRAMES,
  GREEN_LIGHT_GO_FRAMES,
  HAZARD_CAR_SLOWING,
  HAZARD_GREEN_LIGHT,
  HAZARD_NONE,
  HAZARD_RED_LIGHT,
  HAZARD_SOUND_FILES,
  HAZARD_STOP_SIGN,
  LEAD_ON_FRAMES,
  LEAD_RELEASE_S,
  STOP_EARLY_ON_VOTES,
  STOP_ON_VOTES,
  STOP_RELEASE_S,
  STOP_SIGN_ON_FRAMES,
  STOP_SIGN_RELEASE_S,
  VISUAL_FADE_S,
  VISUAL_MIN_HOLD_S,
  HazardAlertDetector,
  read_hazard_alerts_enabled,
)
from openpilot.starpilot.audio.sound_pack import read_wav

NS = 1_000_000_000
DT_NS = 50_000_000  # 20 Hz model cadence


def _model(
  v0: float = 15.0,
  vend: float = 15.0,
  xend: float = 150.0,
  yaw_end: float = 0.0,
  desired_accel: float = 0.0,
  leads=(),
):
  return SimpleNamespace(
    velocity=SimpleNamespace(x=[v0, vend]),
    position=SimpleNamespace(x=[0.0, xend]),
    orientation=SimpleNamespace(z=[0.0, yaw_end]),
    action=SimpleNamespace(desiredAcceleration=desired_accel),
    leadsV3=list(leads),
  )


def _cam_lead(prob: float = 0.9, x: float = 35.0, y: float = 0.2, v0: float = 10.0, v2: float | None = None, a0: float = 0.0):
  return SimpleNamespace(
    prob=prob,
    x=[x],
    y=[y],
    v=[v0] if v2 is None else [v0, v2],
    a=[a0],
  )


def _radar_lead(present: bool = True, prob: float = 0.9, d_rel: float = 35.0, v_rel: float = -4.0, a_lead: float = 0.0):
  return SimpleNamespace(present=present, modelProb=prob, dRel=d_rel, vRel=v_rel, aLeadK=a_lead)


def _fake_sm(v_ego: float, model, lead=None, sign_conf: float = 0.0, m_frame: int = 1, s_frame: int = 1, now_s: float = 100.0):
  dets = [SimpleNamespace(confidence=sign_conf)] if sign_conf > 0 else []
  sign_msg = SimpleNamespace(vision=SimpleNamespace(stopSigns=SimpleNamespace(status="valid", detections=dets)))
  data = {
    "carState": SimpleNamespace(vEgo=v_ego),
    "modelV2": model,
    "radarState": SimpleNamespace(leadOne=lead if lead is not None else _radar_lead(present=False)),
    "slcVisionObservation": sign_msg,
  }

  class FakeSM:
    def __init__(self):
      self.data = data
      self.recv_frame = {"carState": m_frame, "modelV2": m_frame, "radarState": m_frame, "slcVisionObservation": s_frame}
      self.recv_time = {k: now_s for k in data}

    def __getitem__(self, k):
      return self.data[k]

  return FakeSM()


def test_red_light_triggers_after_voting_and_holds_visual():
  det = HazardAlertDetector()
  t = 10 * NS
  stop_m = _model(v0=15.0, vend=1.0, xend=60.0, yaw_end=0.02)
  voiced = []
  for i in range(STOP_ON_VOTES):
    st = det.update(15.0, stop_m, None, 0.0, t + i * DT_NS)
    if st.voice_alert:
      voiced.append((i, st.voice_alert))
  assert voiced == [(STOP_ON_VOTES - 1, HAZARD_RED_LIGHT)]
  assert st.visual_hazard == HAZARD_RED_LIGHT
  assert st.visual_alpha == 1.0

  # Clear condition immediately (car slows to a stop) -> visual still held for VISUAL_MIN_HOLD_S, then fades smoothly
  clear_m = _model(v0=15.0, vend=15.0, xend=150.0)
  t_trigger = t + (STOP_ON_VOTES - 1) * DT_NS
  st_mid = det.update(0.0, clear_m, None, 0.0, t_trigger + int(1.5 * NS))
  assert st_mid.active_hazards == ()
  assert st_mid.visual_hazard == HAZARD_RED_LIGHT
  assert st_mid.visual_alpha == 1.0

  st_fade = det.update(0.0, clear_m, None, 0.0, t_trigger + int((VISUAL_MIN_HOLD_S - VISUAL_FADE_S / 2) * NS))
  assert st_fade.visual_hazard == HAZARD_RED_LIGHT
  assert 0.1 < st_fade.visual_alpha < 0.9

  st_gone = det.update(0.0, clear_m, None, 0.0, t_trigger + int((VISUAL_MIN_HOLD_S + 0.1) * NS))
  assert st_gone.visual_hazard == HAZARD_NONE
  assert st_gone.visual_alpha == 0.0


def test_red_light_early_stage_triggers():
  det = HazardAlertDetector()
  t = 10 * NS
  early_m = _model(v0=18.0, vend=10.0, xend=140.0, yaw_end=0.02, desired_accel=-0.5)
  fired = HAZARD_NONE
  for i in range(STOP_EARLY_ON_VOTES):
    st = det.update(18.0, early_m, None, 0.0, t + i * DT_NS)
    if st.voice_alert:
      fired = st.voice_alert
  assert fired == HAZARD_RED_LIGHT


def test_red_light_vetoed_by_lead_or_curve():
  # Weak camera lead vetoes red light
  det = HazardAlertDetector()
  t = 10 * NS
  m_lead = _model(v0=15.0, vend=1.0, xend=60.0, leads=[_cam_lead(prob=0.4, x=50.0, v0=15.0)])
  for i in range(25):
    st = det.update(15.0, m_lead, None, 0.0, t + i * DT_NS)
    assert st.voice_alert != HAZARD_RED_LIGHT

  # Sharp curve (high yaw) vetoes red light
  det2 = HazardAlertDetector()
  m_curve = _model(v0=15.0, vend=1.0, xend=60.0, yaw_end=0.45)
  for i in range(25):
    st = det2.update(15.0, m_curve, None, 0.0, t + i * DT_NS)
    assert st.voice_alert == HAZARD_NONE


def test_stop_sign_triggers_and_disambiguates_from_red_light():
  det = HazardAlertDetector()
  t = 10 * NS
  # Single flash does nothing
  st = det.update(12.0, _model(), None, 0.90, t)
  assert st.voice_alert == HAZARD_NONE

  # 4 confirmed frames trigger STOP_SIGN even when model also plans a stop (no double-fire as RED_LIGHT)
  stop_m = _model(v0=12.0, vend=1.0, xend=45.0)
  voiced = []
  for i in range(25):
    conf = 0.85 if i < STOP_SIGN_ON_FRAMES + 5 else 0.0
    st = det.update(12.0, stop_m, None, conf, t + (i + 1) * DT_NS)
    if st.voice_alert:
      voiced.append(st.voice_alert)
  assert voiced == [HAZARD_STOP_SIGN]
  assert HAZARD_RED_LIGHT not in st.active_hazards


def test_car_slowing_triggers_from_camera_and_ignores_other_lane():
  # Car in adjacent lane (|y| > 3m) ignored
  det_adj = HazardAlertDetector()
  t = 10 * NS
  m_adj = _model(leads=[_cam_lead(prob=0.9, x=30.0, y=3.6, v0=10.0)])
  for i in range(15):
    assert det_adj.update(18.0, m_adj, None, 0.0, t + i * DT_NS).voice_alert == HAZARD_NONE

  # In-lane car slowing / predicted to slow in 2s triggers after LEAD_ON_FRAMES
  det = HazardAlertDetector()
  m_slow = _model(leads=[_cam_lead(prob=0.9, x=35.0, y=0.3, v0=17.5, v2=13.0)])
  voiced = []
  for i in range(LEAD_ON_FRAMES):
    st = det.update(18.0, m_slow, None, 0.0, t + i * DT_NS)
    if st.voice_alert:
      voiced.append((i, st.voice_alert))
  assert voiced == [(LEAD_ON_FRAMES - 1, HAZARD_CAR_SLOWING)]
  assert st.visual_hazard == HAZARD_CAR_SLOWING


def test_priority_car_slowing_beats_stop_sign_and_red_light():
  det = HazardAlertDetector()
  t = 10 * NS
  # Both stop sign and slowing lead confirm on the same frame -> CAR_SLOWING wins
  m_slow = _model(leads=[_cam_lead(prob=0.9, x=30.0, y=0.0, v0=10.0)])
  voiced = []
  for i in range(LEAD_ON_FRAMES):
    # Start stop sign late so both cross threshold on the same frame
    conf = 0.9 if i >= LEAD_ON_FRAMES - STOP_SIGN_ON_FRAMES else 0.0
    st = det.update(18.0, m_slow, None, conf, t + i * DT_NS)
    if st.voice_alert:
      voiced.append(st.voice_alert)
  assert voiced == [HAZARD_CAR_SLOWING]
  assert st.active_hazards == (HAZARD_CAR_SLOWING, HAZARD_STOP_SIGN)
  assert st.visual_hazard == HAZARD_CAR_SLOWING


def test_hysteresis_and_cooldown_prevent_spam():
  det = HazardAlertDetector()
  t = 10 * NS
  m_slow = _model(leads=[_cam_lead(prob=0.9, x=30.0, y=0.0, v0=10.0)])
  m_clear = _model()

  # First trigger
  for i in range(LEAD_ON_FRAMES):
    st = det.update(18.0, m_slow, None, 0.0, t)
    t += DT_NS
  assert st.voice_alert == HAZARD_CAR_SLOWING
  t_first = t - DT_NS

  # Stays active past cooldown -> must NOT re-trigger (latched until release)
  t = t_first + int((COOLDOWN_S[HAZARD_CAR_SLOWING] + 5.0) * NS)
  assert det.update(18.0, m_slow, None, 0.0, t).voice_alert == HAZARD_NONE

  # Release (clear votes + wait LEAD_RELEASE_S)
  for _ in range(12):
    det.update(18.0, m_clear, None, 0.0, t)
    t += DT_NS
  t += int((LEAD_RELEASE_S + 0.2) * NS)
  det.update(18.0, m_clear, None, 0.0, t)

  # Now re-armed AND past cooldown -> triggers again!
  fired = HAZARD_NONE
  for _ in range(LEAD_ON_FRAMES):
    t += DT_NS
    st = det.update(18.0, m_slow, None, 0.0, t)
    if st.voice_alert:
      fired = st.voice_alert
  assert fired == HAZARD_CAR_SLOWING

  # Immediately release again, but BEFORE cooldown expires -> must NOT re-trigger
  for _ in range(12):
    t += DT_NS
    det.update(18.0, m_clear, None, 0.0, t)
  t += int((LEAD_RELEASE_S + 0.2) * NS)
  det.update(18.0, m_clear, None, 0.0, t)
  for _ in range(LEAD_ON_FRAMES):
    t += DT_NS
    assert det.update(18.0, m_slow, None, 0.0, t).voice_alert == HAZARD_NONE


def test_speed_gating_and_global_voice_gap():
  det = HazardAlertDetector()
  t = 10 * NS
  # Parked / crawling -> never triggers
  m_slow = _model(leads=[_cam_lead(prob=0.9, x=15.0, y=0.0, v0=0.0)])
  for i in range(20):
    assert det.update(3.0, m_slow, None, 0.95, t + i * DT_NS).voice_alert == HAZARD_NONE

  # Trigger stop sign first, then slowing car 1s later -> blocked by GLOBAL_VOICE_GAP_S
  t = 20 * NS
  for i in range(STOP_SIGN_ON_FRAMES):
    st = det.update(15.0, _model(), None, 0.9, t + i * DT_NS)
  assert st.voice_alert == HAZARD_STOP_SIGN

  t2 = t + int(1.0 * NS)
  for i in range(LEAD_ON_FRAMES):
    st2 = det.update(18.0, m_slow, None, 0.0, t2 + i * DT_NS)
    assert st2.voice_alert == HAZARD_NONE
  # Visual still upgrades immediately to higher-priority CAR_SLOWING!
  assert st2.visual_hazard == HAZARD_CAR_SLOWING

  # Once global gap passes, a fresh hazard can speak
  t3 = t + int((GLOBAL_VOICE_GAP_S + 0.5) * NS)
  assert det.update(18.0, m_slow, None, 0.0, t3).voice_alert == HAZARD_CAR_SLOWING


def test_submaster_frame_dedup_matches_60hz_and_20hz():
  det_20 = HazardAlertDetector()
  det_60 = HazardAlertDetector()
  m_slow = _model(leads=[_cam_lead(prob=0.9, x=30.0, y=0.0, v0=10.0)])
  t0 = 100 * NS

  v20 = v60 = HAZARD_NONE
  for frame in range(1, LEAD_ON_FRAMES + 1):
    now_ns = t0 + frame * DT_NS
    sm = _fake_sm(18.0, m_slow, m_frame=frame, s_frame=frame, now_s=now_ns * 1e-9)
    st20 = det_20.update_from_sm(sm, now_ns)
    if st20.voice_alert:
      v20 = st20.voice_alert
    # Call 3x per model frame (simulating 60 Hz UI)
    for sub in range(3):
      st60 = det_60.update_from_sm(sm, now_ns + sub * 16_000_000)
      if st60.voice_alert:
        v60 = st60.voice_alert

  assert v20 == HAZARD_CAR_SLOWING
  assert v60 == HAZARD_CAR_SLOWING


def test_settings_toggle_defaults_on_and_disables_cleanly():
  class FakeParams:
    def __init__(self, data):
      self.data = data

    def get(self, k):
      return self.data.get(k)

    def get_bool(self, k):
      return bool(self.data.get(k))

  assert read_hazard_alerts_enabled(FakeParams({})) is True
  assert read_hazard_alerts_enabled(FakeParams({HAZARD_ALERTS_KEY: True})) is True
  assert read_hazard_alerts_enabled(FakeParams({HAZARD_ALERTS_KEY: False})) is False

  det = HazardAlertDetector()
  t = 10 * NS
  for i in range(10):
    st = det.update(15.0, _model(), None, 0.95, t + i * DT_NS, enabled=False)
    assert st.voice_alert == HAZARD_NONE
    assert st.visual_hazard == HAZARD_NONE


def test_wav_assets_and_soundd_native_slot_budget():
  sounds_dir = Path(__file__).resolve().parents[3] / "selfdrive/assets/sounds"
  for hid in HAZARD_ALERT_IDS:
    assert hid > 0
    wav_path = sounds_dir / HAZARD_SOUND_FILES[hid]
    assert wav_path.is_file(), f"Missing {wav_path}"
    pcm = read_wav(wav_path)
    assert pcm.ndim == 1
    assert 24_000 <= len(pcm) <= 240_000  # 0.5 s .. 5.0 s at 48 kHz (well below 1,440,000 native limit)
    assert np.isfinite(pcm).all()
    assert float(np.max(np.abs(pcm))) > 0.25  # clearly audible, non-silent

  # Verify sound_list slot count stays within NativePlayback's 16-slot limit
  soundd_path = Path(__file__).resolve().parents[3] / "selfdrive/ui/soundd.py"
  tree = ast.parse(soundd_path.read_text())
  sound_list_node = next(n for n in tree.body if isinstance(n, ast.AnnAssign) and n.target.id == "sound_list")
  assert len(sound_list_node.value.keys) <= 16


def test_soundd_safety_priority_contract():
  """Verify soundd.py logic: openpilot alerts always preempt hazards, and hazards never preempt openpilot alerts."""
  source = (Path(__file__).resolve().parents[3] / "selfdrive/ui/soundd.py").read_text()
  # Verify all 3 hazard IDs are registered in sound_list and ALERT_VOLUME_KEYS
  for name in ("HAZARD_RED_LIGHT", "HAZARD_STOP_SIGN", "HAZARD_CAR_SLOWING", "HAZARD_GREEN_LIGHT"):
    assert f"{name}:" in source
  # Verify openpilot alert check runs before hazard voice selection in get_audible_alert
  idx_new = source.index("if new_alert != AudibleAlert.none:")
  idx_haz = source.index("elif hazard_voice != HAZARD_NONE and self.current_alert in (AudibleAlert.none, *HAZARD_ALERT_IDS):")
  assert idx_new < idx_haz


def test_green_light_triggers_while_stopped_and_clears_on_gas():
  det = HazardAlertDetector()
  t = 10 * NS
  stopped_m = _model(v0=0.0, vend=0.2, xend=4.0, desired_accel=-0.4)
  go_m = _model(v0=0.0, vend=8.0, xend=45.0, desired_accel=0.6)

  # Arm while stationary at predicted red light
  for _ in range(GREEN_LIGHT_ARM_FRAMES):
    st = det.update(0.0, stopped_m, None, 0.0, t)
    assert st.voice_alert == HAZARD_NONE
    t += DT_NS

  # Model stop clears -> fires GREEN_LIGHT after GREEN_LIGHT_GO_FRAMES
  voiced = []
  for _ in range(GREEN_LIGHT_GO_FRAMES + 3):
    st = det.update(0.0, go_m, None, 0.0, t)
    if st.voice_alert:
      voiced.append(st.voice_alert)
    t += DT_NS
  assert voiced == [HAZARD_GREEN_LIGHT]
  assert st.visual_hazard == HAZARD_GREEN_LIGHT
  assert st.visual_alpha == 1.0

  # Does not re-fire during the same stop even if model flickers back to stopped then go
  t += int((COOLDOWN_S[HAZARD_GREEN_LIGHT] + 2.0) * NS)
  for _ in range(GREEN_LIGHT_ARM_FRAMES):
    assert det.update(0.0, stopped_m, None, 0.0, t).voice_alert == HAZARD_NONE
    t += DT_NS
  for _ in range(GREEN_LIGHT_GO_FRAMES + 2):
    assert det.update(0.0, go_m, None, 0.0, t).voice_alert == HAZARD_NONE
    t += DT_NS

  # Driver presses gas -> visual clears immediately
  st_gas = det.update(0.5, go_m, None, 0.0, t, gas_pressed=True)
  assert st_gas.visual_hazard == HAZARD_NONE

  # Drive away (>= 3 m/s), then stop at a new light past cooldown -> re-arms and fires again
  det.update(10.0, go_m, None, 0.0, t + DT_NS)
  t += int((COOLDOWN_S[HAZARD_GREEN_LIGHT] + 2.0) * NS)
  for _ in range(GREEN_LIGHT_ARM_FRAMES):
    det.update(0.0, stopped_m, None, 0.0, t)
    t += DT_NS
  fired = HAZARD_NONE
  for _ in range(GREEN_LIGHT_GO_FRAMES):
    st = det.update(0.0, go_m, None, 0.0, t)
    if st.voice_alert:
      fired = st.voice_alert
    t += DT_NS
  assert fired == HAZARD_GREEN_LIGHT


def test_green_light_suppressed_by_stop_sign_close_lead_or_park():
  stopped_m = _model(v0=0.0, vend=0.2, xend=4.0, desired_accel=-0.4)
  go_m = _model(v0=0.0, vend=8.0, xend=45.0, desired_accel=0.6)

  # 1. Stop sign seen -> never fires green light
  det1 = HazardAlertDetector()
  t = 10 * NS
  for _ in range(GREEN_LIGHT_ARM_FRAMES):
    det1.update(0.0, stopped_m, None, 0.85, t)
    t += DT_NS
  for _ in range(GREEN_LIGHT_GO_FRAMES + 2):
    assert det1.update(0.0, go_m, None, 0.0, t).voice_alert == HAZARD_NONE
    t += DT_NS

  # 2. Close stopped lead car -> never fires green light
  det2 = HazardAlertDetector()
  t = 10 * NS
  close_stopped = _model(v0=0.0, vend=0.2, xend=4.0, leads=[_cam_lead(prob=0.9, x=8.0, v0=0.0)])
  for _ in range(GREEN_LIGHT_ARM_FRAMES):
    det2.update(0.0, close_stopped, None, 0.0, t)
    t += DT_NS
  for _ in range(GREEN_LIGHT_GO_FRAMES + 2):
    assert det2.update(0.0, go_m, None, 0.0, t).voice_alert == HAZARD_NONE
    t += DT_NS

  # 3. Not in drive (park/reverse) -> never fires green light
  det3 = HazardAlertDetector()
  t = 10 * NS
  for _ in range(GREEN_LIGHT_ARM_FRAMES):
    det3.update(0.0, stopped_m, None, 0.0, t, in_drive=False)
    t += DT_NS
  for _ in range(GREEN_LIGHT_GO_FRAMES + 2):
    assert det3.update(0.0, go_m, None, 0.0, t, in_drive=False).voice_alert == HAZARD_NONE
    t += DT_NS
