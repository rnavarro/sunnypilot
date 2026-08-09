"""
DEBUG INSTRUMENTATION - NOT FOR UPSTREAM. Logging only; no control value is ever written.

Diagnoses why stock ACC engagement is refused on Chrysler Pacifica Hybrid.

Background: `pcmEnable` is a single-frame rising-edge event (car_specific.py). The
openpilot state machine consumes it in SelfdriveD.step() and refuses to enable if ANY
ET.NO_ENTRY event is present on that exact frame. MADS then mutates the event list
BEFORE publish_selfdriveState(), unconditionally removing pcmDisable, buttonCancel,
pedalPressed and wrongCruiseMode (mads.py). Three of those carry NO_ENTRY, so the true
blocker is invisible in the logged onroadEvents and shows no alert on screen.

This module captures the PRE-MADS truth plus a ring buffer of context, so a single drive
is enough to identify the blocker. Drive cycles are expensive; log volume is not.

ALWAYS ON. There is deliberately no enable flag and no new param: being on this branch
means the logging is wanted, and a flag left off would waste a drive. (A new param is
also impossible without a device rebuild - common/params_keys.h compiles into the
prebuilt params_pyx.so.)

SAFETY CONTRACT
  * selfdrived / controlsd only ever call the module-level functions at the bottom of
    this file. Each one is individually wrapped so that no exception - of any kind -
    can propagate into the control processes.
  * Read-only. Nothing here assigns to CC, CS, sd.events, sd.events_sp, MADS state, or
    any other live object. Event lists are copied with list() before being retained,
    precisely because MADS mutates the original in place.
  * Pure Python. No scons/Cython changes, so the device's `prebuilt` marker stays valid.
"""

import time
from collections import deque

from openpilot.common.swaglog import cloudlog

# 100 Hz. Generous on purpose - we would rather over-capture than burn another drive.
PRE_FRAMES = 1000   # 10 s of context before a trigger
POST_FRAMES = 500   # 5 s of full-rate capture after a trigger
CHUNK = 20          # frames per cloudlog line when flushing the ring buffer

# Writing all PRE_FRAMES at once costs ~30 ms (MEASURED), which would stall the 100 Hz
# selfdrived loop for three cycles and could itself trip a comm-issue disengage. The
# flush is therefore queued and drained a chunk at a time, bounding the per-frame cost.
FLUSH_CHUNKS_PER_FRAME = 1

# Edge triggers (something actually changed) fire without restriction. Level triggers
# describe a steady state that can persist for minutes; without a cooldown they re-arm
# every frame via the retrigger path and pin the logger at 100 Hz for the whole drive,
# which risks rotating the interesting frames out of swaglog. 30 s bounds the duty cycle.
LEVEL_TRIGGER_COOLDOWN = 30.0

# Bounded, so a systematic failure cannot spam the log at 100 Hz.
MAX_LOGGED_ERRORS = 20
ERRORS: list = []   # (where, repr(exc)) - the offline harness asserts this stays empty


def _report_error(where: str, exc: BaseException) -> None:
  """Never raises. Records and rate-limits tracer-internal failures."""
  try:
    if len(ERRORS) < MAX_LOGGED_ERRORS:
      ERRORS.append((where, repr(exc)))
      cloudlog.event("cruise_trace_ERROR", where=where, err=repr(exc), n=len(ERRORS))
  except Exception:
    pass


class RingTracer:
  """Ring buffer of per-frame snapshots, flushed when something interesting happens."""

  def __init__(self, tag: str, pre: int = PRE_FRAMES, post: int = POST_FRAMES):
    self.tag = tag
    self.buf: deque = deque(maxlen=pre)
    self.post = post
    self.post_left = 0
    self.seq = 0
    self.dump_id = 0
    self.last_level_trigger = -1e9
    self.pending: deque = deque()   # queued pre-trigger chunks, drained a few per frame

  def record(self, snap: dict) -> None:
    self.seq += 1
    snap["n"] = self.seq
    snap["t"] = round(time.monotonic(), 4)
    self.buf.append(snap)

    # drain a bounded slice of any queued pre-trigger flush
    for _ in range(FLUSH_CHUNKS_PER_FRAME):
      if not self.pending:
        break
      did, i, chunk = self.pending.popleft()
      cloudlog.event(f"{self.tag}_pre", did=did, i=i, d=chunk)

    # full-rate capture for a while after a trigger
    if self.post_left > 0:
      self.post_left -= 1
      cloudlog.event(f"{self.tag}_post", did=self.dump_id, d=snap)

  def trigger(self, reason: str, level: bool = False, **extra) -> None:
    """Flush the pre-trigger ring buffer and start a post-trigger capture window.

    level=True marks a steady-state condition, which is rate limited (see above).
    """
    now = time.monotonic()
    if level:
      if now - self.last_level_trigger < LEVEL_TRIGGER_COOLDOWN:
        return
      self.last_level_trigger = now

    # already flushing - just extend the window and note the extra reason
    if self.post_left > 0:
      cloudlog.event(f"{self.tag}_retrigger", did=self.dump_id, reason=reason, **extra)
      self.post_left = self.post
      return

    self.dump_id += 1
    frames = list(self.buf)
    cloudlog.event(f"{self.tag}_TRIGGER", did=self.dump_id, reason=reason,
                   n_pre=len(frames), **extra)
    # queue, do not write: record() drains this a chunk at a time (see above)
    self.pending.clear()
    for i in range(0, len(frames), CHUNK):
      self.pending.append((self.dump_id, i, frames[i:i + CHUNK]))
    self.post_left = self.post


# --------------------------------------------------------------------------------------
# shared read-only helpers
# --------------------------------------------------------------------------------------

def _buttons(CS) -> list:
  try:
    return [[str(b.type), bool(b.pressed)] for b in CS.buttonEvents]
  except Exception:
    return []


def event_names(events_mapping, ids) -> list:
  from openpilot.selfdrive.selfdrived.events import EVENT_NAME
  return [EVENT_NAME.get(e, f"unknown({e})") for e in ids]


def no_entry_subset(events_mapping, ids) -> list:
  """Which of the present events carry NO_ENTRY - i.e. which one actually blocked us."""
  from openpilot.selfdrive.selfdrived.events import EVENT_NAME, ET
  return [EVENT_NAME.get(e, f"unknown({e})") for e in ids if ET.NO_ENTRY in events_mapping.get(e, {})]


def event_types_of(events_mapping, ids) -> dict:
  from openpilot.selfdrive.selfdrived.events import EVENT_NAME
  return {EVENT_NAME.get(e, f"unknown({e})"): sorted(events_mapping.get(e, {}).keys()) for e in ids}


def _icbm(ss_sp) -> dict:
  """selfdriveStateSP.intelligentCruiseButtonManagement - is sunnypilot injecting
  cruise buttons to move the set speed? A separate investigation needs this recorded."""
  try:
    i = ss_sp.intelligentCruiseButtonManagement
    return {"st": str(i.state), "btn": str(i.sendButton), "vt": round(float(i.vTarget), 2)}
  except Exception:
    return {}


# --------------------------------------------------------------------------------------
# device tracer: selfdrived
# --------------------------------------------------------------------------------------

class SelfdriveTracer:
  """Instruments SelfdriveD.step() around the state machine / MADS boundary, via cloudlog.

  Implements the same four hook points as OfflineTracer so the two are interchangeable.
  """

  def __init__(self):
    self.t = RingTracer("cruise_sd")
    self.prev_ce = False
    self.prev_ca = False
    self.prev_strip: tuple = ()
    self.prev_ev: tuple = ()

  # ---- (1) AFTER update_events() + state_machine.update(), BEFORE mads.update() ----
  def pre_mads(self, sd, CS) -> dict:
    m = sd.events.get_events_mapping()
    # list() is mandatory: sd.events.events is the live list MADS is about to mutate.
    ids = list(sd.events.events)
    ids_sp = list(sd.events_sp.events)

    cst = CS.cruiseState
    return {
      # what the state machine actually saw, before MADS edited it
      "ev": event_names(m, ids),
      "ne": no_entry_subset(m, ids),          # <-- the answer lives here
      "evsp": event_names(sd.events_sp.get_events_mapping(), ids_sp),
      "en": bool(sd.enabled), "ac": bool(sd.active),
      "st": str(sd.state_machine.state),
      "at": list(sd.state_machine.current_alert_types),
      "init": bool(sd.initialized),
      "frame": int(sd.sm.frame),
      # cruise
      "ce": bool(cst.enabled), "ca": bool(cst.available),
      "cprev": bool(sd.CS_prev.cruiseState.enabled),
      "cn": bool(cst.nonAdaptive), "cstill": bool(cst.standstill),
      "cspd": round(float(cst.speed), 2),
      # pedals / motion
      "br": bool(CS.brakePressed), "ga": bool(CS.gasPressed),
      "v": round(float(CS.vEgo), 2), "still": bool(CS.standstill),
      "gear": str(CS.gearShifter), "sp": bool(CS.steeringPressed),
      # faults
      "af": bool(CS.accFaulted), "cv": bool(CS.canValid),
      "sft": bool(CS.steerFaultTemporary), "sfp": bool(CS.steerFaultPermanent),
      # buttons
      "btn": _buttons(CS),
      # MADS config (constant, but cheap and removes all doubt about what was running)
      "mtog": bool(sd.mads.enabled_toggle),
      "mmain": bool(sd.mads.main_enabled_toggle),
      "muem": bool(sd.mads.unified_engagement_mode),
    }

  # ---- (2) AFTER mads.update(): what MADS left behind ----
  def post_mads(self, sd, CS, snap) -> None:
    if snap is None:
      return
    m = sd.events.get_events_mapping()
    ids = list(sd.events.events)
    post = event_names(m, ids)
    snap["post"] = post
    snap["postne"] = no_entry_subset(m, ids)
    snap["strip"] = [n for n in snap["ev"] if n not in post]   # what MADS erased from the logs
    snap["added"] = [n for n in post if n not in snap["ev"]]
    snap["me"] = bool(sd.mads.enabled)
    snap["ma"] = bool(sd.mads.active)
    snap["ms"] = str(sd.mads.state_machine.state)
    # block_unified_engagement_mode() is a pure predicate (mads.py) - read-only.
    snap["mblk"] = bool(sd.mads.block_unified_engagement_mode())

  # ---- (3) AFTER update_alerts(): what the driver would have seen ----
  def post_alerts(self, sd, CS, snap) -> None:
    if snap is None:
      return
    a = sd.AM.current_alert
    snap["a1"] = str(a.alert_text_1)
    snap["a2"] = str(a.alert_text_2)
    snap["atype"] = str(a.alert_type)

  # ---- (4) AFTER publish_selfdriveState(): record + decide whether to flush ----
  def post_publish(self, sd, CS, snap) -> None:
    if snap is None:
      return
    from openpilot.selfdrive.selfdrived.events import ET
    m = sd.events.get_events_mapping()
    ids = list(sd.events.events)
    snap["pub"] = event_names(m, ids)
    snap["engageable"] = not sd.events.contains(ET.NO_ENTRY)
    try:
      snap["icbm"] = {"st": str(sd.icbm.state), "btn": str(sd.icbm.cruise_button),
                      "vt": round(float(sd.icbm.v_target), 2)}
    except Exception:
      snap["icbm"] = {}

    self.t.record(snap)

    # ---- triggers: deliberately broad, edge-triggered first ----
    pre_names = snap["ev"]
    blockers = snap["ne"]
    ce, ca = snap["ce"], snap["ca"]

    # MADS strips something on ~99% of frames (MEASURED: 5913/5999 on the August drive),
    # so "stripped anything" is a level condition, not an event. What is informative is
    # the stripped set *changing*; likewise for the pre-MADS event set.
    strip = tuple(snap.get("strip") or ())
    ev = tuple(pre_names)

    if "pcmEnable" in pre_names:
      self.t.trigger("pcmEnable", blockers=blockers, enabled=snap["en"], strip=list(strip))
    elif "buttonEnable" in pre_names:
      self.t.trigger("buttonEnable", blockers=blockers, enabled=snap["en"], strip=list(strip))
    elif ce != self.prev_ce:
      self.t.trigger("cruiseEnabled_edge", to=ce, blockers=blockers)
    elif ca != self.prev_ca:
      self.t.trigger("cruiseAvail_edge", to=ca, blockers=blockers)
    elif snap["btn"]:
      self.t.trigger("button", btn=snap["btn"], blockers=blockers)
    elif strip != self.prev_strip:
      self.t.trigger("mads_strip_change", strip=list(strip), was=list(self.prev_strip), blockers=blockers)
    elif ev != self.prev_ev:
      self.t.trigger("events_change", ev=list(ev), was=list(self.prev_ev), blockers=blockers)
    elif ca and blockers:
      # ACC main is on and something would refuse engagement - catch it before the press
      self.t.trigger("blocker_while_available", level=True, blockers=blockers)

    self.prev_ce, self.prev_ca = ce, ca
    self.prev_strip, self.prev_ev = strip, ev


# --------------------------------------------------------------------------------------
# device tracer: controlsd
# --------------------------------------------------------------------------------------

class ControlsTracer:
  """Instruments the cruise cancel decision in Controls.publish(), via cloudlog."""

  def __init__(self):
    self.t = RingTracer("cruise_cc")
    self.prev_cancel = False
    self.prev_ce = False
    self.prev_enabled = False
    self.prev_icbm_btn = None

  def update(self, ctl, CC, CS) -> None:
    sm = ctl.sm
    cancel = bool(CC.cruiseControl.cancel)
    ss = sm["selfdriveState"]
    ss_sp = sm["selfdriveStateSP"]
    cst = CS.cruiseState

    # cross-process skew: catches a 1-frame race between carState and selfdriveState
    mt_cs = sm.logMonoTime.get("carState", 0)
    mt_ss = sm.logMonoTime.get("selfdriveState", 0)

    icbm = _icbm(ss_sp)
    snap = {
      "cancel": cancel,
      "ccen": bool(CC.enabled), "cclat": bool(CC.latActive), "cclong": bool(CC.longActive),
      "ccov": bool(CC.cruiseControl.override), "ccres": bool(CC.cruiseControl.resume),
      "ce": bool(cst.enabled), "ca": bool(cst.available), "cn": bool(cst.nonAdaptive),
      "ssen": bool(ss.enabled), "ssac": bool(ss.active),
      "ssst": str(ss.state), "sseng": bool(ss.engageable),
      "a1": str(ss.alertText1), "a2": str(ss.alertText2),
      "me": bool(ss_sp.mads.enabled), "ma": bool(ss_sp.mads.active),
      "mav": bool(ss_sp.mads.available),
      "icbm": icbm,
      "v": round(float(CS.vEgo), 2),
      "btn": _buttons(CS),
      "pcm": bool(ctl.CP.pcmCruise),
      "mt_cs": mt_cs, "mt_ss": mt_ss,
      "skew_ms": round((mt_cs - mt_ss) / 1e6, 2),
    }
    self.t.record(snap)

    icbm_btn = icbm.get("btn")
    if cancel != self.prev_cancel:
      self.t.trigger("cancel_edge", to=cancel, ssen=snap["ssen"], ce=snap["ce"],
                     skew_ms=snap["skew_ms"], a1=snap["a1"])
    elif snap["ce"] != self.prev_ce:
      self.t.trigger("cruiseEnabled_edge", to=snap["ce"], cancel=cancel, ssen=snap["ssen"])
    elif snap["ccen"] != self.prev_enabled:
      self.t.trigger("ccEnabled_edge", to=snap["ccen"], cancel=cancel)
    elif icbm_btn is not None and icbm_btn != self.prev_icbm_btn:
      # sunnypilot injecting a cruise button to move the set speed
      self.t.trigger("icbm_button", icbm=icbm, ce=snap["ce"], cancel=cancel)
    elif snap["btn"]:
      self.t.trigger("button", btn=snap["btn"], cancel=cancel)

    self.prev_cancel = cancel
    self.prev_ce = snap["ce"]
    self.prev_enabled = snap["ccen"]
    self.prev_icbm_btn = icbm_btn


# --------------------------------------------------------------------------------------
# OFFLINE REPLAY INSTRUMENTATION
#
# Same four hook points, but accumulates full-fidelity dicts in memory instead of
# cloudlogging. The harness swaps it in with `cruise_trace.HOOK = OfflineTracer()`.
# This is the ONLY way to observe the event list *between* state_machine.update() and
# mads.update(), because MADS mutates the list in place before anything is published.
# --------------------------------------------------------------------------------------

class OfflineTracer:
  """Records a full per-frame snapshot of the event list across the MADS boundary."""

  def __init__(self):
    self.frames = []
    self.cur_t = 0.0   # logMonoTime (s) of the carState being stepped; set by the harness

  def pre_mads(self, sd, CS):
    """AFTER update_events() and state_machine.update(), BEFORE mads.update()."""
    m = sd.events.get_events_mapping()
    ids = list(sd.events.events)
    snap = {
      "sm_frame": sd.sm.frame,
      "initialized": bool(sd.initialized),
      "t": self.cur_t,
      # ---- (1) the complete pre-MADS event list ----
      "pre_events": event_names(m, ids),
      "pre_event_ids": ids,
      # ---- (2) which of them carry NO_ENTRY ----
      "pre_no_entry": no_entry_subset(m, ids),
      "pre_event_types": event_types_of(m, ids),
      # ---- state machine outcome, computed from the PRE list ----
      "sd_enabled": bool(sd.enabled),
      "sd_active": bool(sd.active),
      "sd_state": str(sd.state_machine.state),
      "alert_types": list(sd.state_machine.current_alert_types),
      # carState context
      "cs_enabled": bool(CS.cruiseState.enabled),
      "cs_available": bool(CS.cruiseState.available),
      "cs_nonAdaptive": bool(CS.cruiseState.nonAdaptive),
      "cs_prev_enabled": bool(sd.CS_prev.cruiseState.enabled),
      "vEgo": round(float(CS.vEgo), 3),
      "canValid": bool(CS.canValid),
      "gearShifter": str(CS.gearShifter),
      "brakePressed": bool(CS.brakePressed),
      "gasPressed": bool(CS.gasPressed),
      "standstill": bool(CS.standstill),
      "steeringPressed": bool(CS.steeringPressed),
      "accFaulted": bool(CS.accFaulted),
      "buttonEvents": _buttons(CS),
      # MADS config
      "mads_toggle": bool(sd.mads.enabled_toggle),
      "mads_main_toggle": bool(sd.mads.main_enabled_toggle),
      "mads_uem": bool(sd.mads.unified_engagement_mode),
    }
    return snap

  def post_mads(self, sd, CS, snap):
    """AFTER mads.update() -- (3) what MADS left behind."""
    if snap is None:
      return
    m = sd.events.get_events_mapping()
    ids = list(sd.events.events)
    snap["post_events"] = event_names(m, ids)
    snap["post_no_entry"] = no_entry_subset(m, ids)
    snap["removed_by_mads"] = [n for n in snap["pre_events"] if n not in snap["post_events"]]
    snap["added_by_mads"] = [n for n in snap["post_events"] if n not in snap["pre_events"]]
    snap["mads_enabled"] = bool(sd.mads.enabled)
    snap["mads_active"] = bool(sd.mads.active)
    snap["mads_state"] = str(sd.mads.state_machine.state)

  def post_alerts(self, sd, CS, snap):
    """AFTER update_alerts() -- (4) what the driver would have seen."""
    if snap is None:
      return
    a = sd.AM.current_alert
    snap["alertText1"] = str(a.alert_text_1)
    snap["alertText2"] = str(a.alert_text_2)
    snap["alertType"] = str(a.alert_type)
    snap["alertSize"] = str(a.alert_size)

  def post_publish(self, sd, CS, snap):
    """AFTER publish_selfdriveState() -- what onroadEvents would contain."""
    if snap is None:
      return
    from openpilot.selfdrive.selfdrived.events import ET
    m = sd.events.get_events_mapping()
    ids = list(sd.events.events)
    snap["published_onroadEvents"] = event_names(m, ids)
    snap["engageable"] = not sd.events.contains(ET.NO_ENTRY)
    self.frames.append(snap)


# --------------------------------------------------------------------------------------
# THE SEAM
#
# selfdrived and controlsd call ONLY the functions below. Each one swallows every
# exception, so a bug in this file can never crash a control process on a moving car.
#
# HOOK defaults to the cloudlog tracer at import, so the device is instrumented from
# process start with no flag to forget to turn on. The offline harness replaces HOOK
# (and, if it ever needs to, CC_HOOK) with its own object; the dispatchers below pick
# the replacement up on the next call.
# --------------------------------------------------------------------------------------

HOOK = SelfdriveTracer()
CC_HOOK = ControlsTracer()


def pre_mads(sd, CS):
  h = HOOK
  if h is None:
    return None
  try:
    return h.pre_mads(sd, CS)
  except Exception as e:
    _report_error("pre_mads", e)
    return None


def post_mads(sd, CS, snap) -> None:
  h = HOOK
  if h is None or snap is None:
    return
  try:
    h.post_mads(sd, CS, snap)
  except Exception as e:
    _report_error("post_mads", e)


def post_alerts(sd, CS, snap) -> None:
  h = HOOK
  if h is None or snap is None:
    return
  try:
    h.post_alerts(sd, CS, snap)
  except Exception as e:
    _report_error("post_alerts", e)


def post_publish(sd, CS, snap) -> None:
  h = HOOK
  if h is None or snap is None:
    return
  try:
    h.post_publish(sd, CS, snap)
  except Exception as e:
    _report_error("post_publish", e)


def controls(ctl, CC, CS) -> None:
  h = CC_HOOK
  if h is None:
    return
  try:
    h.update(ctl, CC, CS)
  except Exception as e:
    _report_error("controls", e)
