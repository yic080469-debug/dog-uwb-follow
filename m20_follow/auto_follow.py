"""Automatic acquisition policy. Motion stays in the existing controller.

Only new target pairs advance acquisition. Operator/fault inhibition is stored
outside the container so restarting Docker cannot silently clear a stop.
"""
import json
import math
import os
from pathlib import Path


def stand_target(anchors, now, anchor_ids, tag_id):
    """Recognize the bound bracelet without requiring walking geometry.

    Rising sends no walking axes. Keep a raw 0.5 m proximity guard, identity,
    dual-station freshness and pairing; standing wrist angles and the body's
    distance offset must not decide whether a lying dog recognizes its tag.
    """
    result = {"ready": False, "reason": "stand_waiting_dual_tag", "pair_at": None}
    ages, distances = [], {}
    for name in ("A", "B"):
        a = anchors.get(name) or {}
        expected = anchor_ids.get(name)
        if (expected is None or tag_id is None or a.get("configured_anchor_id") != expected
                or a.get("anchor_id") != expected or a.get("tag_id") != tag_id):
            return {**result, "reason": "stand_tag_identity_unconfirmed"}
        if (a.get("reader_alive") is not True or a.get("reader_error")
                or a.get("reject_reason") or a.get("reacquire_remaining") != 0):
            return {**result, "reason": "stand_tag_unavailable"}
        age, raw_age = a.get("data_age_ms"), a.get("raw_age_ms")
        if not all(type(v) in (int, float) and math.isfinite(v) and 0 <= v <= 300
                   for v in (age, raw_age)):
            return {**result, "reason": "stand_tag_stale"}
        d = a.get("distance_m")
        if type(d) not in (int, float) or not math.isfinite(d) or d <= .5:
            return {**result, "reason": "stand_tag_too_close"}
        ages.append(age)
        distances[name] = d
    if max(ages)-min(ages) > 120:
        return {**result, "reason": "stand_tag_desync"}
    return {"ready": True, "reason": "stand_tag_recognized",
            "pair_at": now-max(ages)/1000, "raw_distance_m": distances}


class AutoFollow:
    # These are controller/search outcomes. They stop motion, then allow a
    # fresh target acquisition without requiring a browser command. Safety and
    # operator faults remain latched by inhibit().
    RECOVERABLE_FAULTS = frozenset((
        "test_rear_turn_stalled", "test_rear_alignment_limit",
        "test_rear_turn_wrong_direction", "test_side_search_limit",
        "test_side_search_stalled", "test_side_wrong_direction",
        "test_heading_jump",
    ))

    def __init__(self, config, state_path):
        self.enabled = config.get("enabled", False)
        self.exclusive = config.get("exclusive_control", False)
        if type(self.enabled) is not bool or type(self.exclusive) is not bool:
            raise ValueError("auto-follow permissions must be booleans")
        self.acquire_s = config.get("acquire_seconds", 1.0)
        self.lost_s = config.get("lost_seconds", 5.0)
        for v, lo, hi in ((self.acquire_s, .5, 5), (self.lost_s, 1, 30)):
            if type(v) not in (int, float) or not math.isfinite(v) or not lo <= v <= hi:
                raise ValueError("invalid auto-follow timing")
        self.path = Path(state_path)
        self.auto_stand = True
        self.stand_input = {"ready": False, "pair_at": None, "reason": "stand_waiting_dual_tag"}
        self.inhibited = False
        self.reason = "waiting_tag"
        self.first = self.previous = self.last_good = None
        self.acquire_samples = 0
        self.attempts = 0
        self.next_attempt = 0.
        self.cooldown_until = 0.
        self.retry_wait_until = 0.
        self.await_reacquire = False
        self.phase = "waiting_tag"
        self.follow_mode = 2
        self.stand_first = self.stand_previous = self.stand_started = None
        self.stand_completed_at = None
        try:
            data = json.loads(self.path.read_text())
            if type(data.get("inhibited")) is not bool:
                raise ValueError("invalid stop state")
            self.auto_stand = data.get("auto_stand", True)
            if type(self.auto_stand) is not bool:
                raise ValueError("invalid auto-stand setting")
            self.inhibited = data["inhibited"]
            if self.inhibited:
                self.reason = data.get("reason", "operator_disarmed")
        except FileNotFoundError:
            pass
        except Exception:
            self.auto_stand = False
            self.inhibited, self.reason = True, "auto_state_unreadable"

    def inhibit(self, reason):
        self.stand_completed_at = None
        self.inhibited, self.reason, self.phase = True, reason, "inhibited"
        self._save()

    def resume(self):
        # Persist first: failure must leave the controller inhibited.
        self._save(False, "waiting_tag")
        self.inhibited, self.reason, self.phase = False, "waiting_tag", "waiting_tag"
        self.first = self.previous = self.last_good = None
        self.stand_first = self.stand_previous = self.stand_started = None
        self.stand_completed_at = None
        self.attempts, self.next_attempt = 0, 0.
        self.cooldown_until, self.await_reacquire = 0., False

    @classmethod
    def is_recoverable_fault(cls, reason):
        return reason in cls.RECOVERABLE_FAULTS

    def recover_after_fault(self, now, reason):
        """Stop-and-wait recovery for a controller/search fault.

        Require a short quiet period and at least one invalid target sample so
        a failed rear turn cannot immediately repeat against the same geometry.
        This state is deliberately not persisted as an operator lock.
        """
        if not self.is_recoverable_fault(reason):
            raise ValueError("fault is not recoverable")
        self.stand_completed_at = None
        self.inhibited = False
        self.reason = reason
        self.phase = "recovering"
        self.first = self.previous = self.last_good = None
        self.attempts, self.next_attempt = 0, 0.
        self.cooldown_until = now + 3.
        self.await_reacquire = True

    def release_for_manual(self, now):
        """Temporarily yield an auto-owned assist mode to the operator."""
        self.stand_completed_at = None
        self.inhibited = False
        self.reason = "manual_handover"
        self.phase = "manual_handover"
        self.first = self.previous = self.last_good = None
        self.attempts, self.next_attempt = 0, 0.
        self.cooldown_until = now + 1.5
        self.await_reacquire = False

    def release_for_manual_lie_down(self, now):
        """Temporarily yield when the operator commands lie-down during follow.

        Never persists an operator lock, and requires the bracelet to leave or
        turn off once before auto-stand/follow can trigger again so the dog
        does not stand right back up while the bracelet is still present.
        """
        self.stand_completed_at = None
        self.stand_first = self.stand_previous = self.stand_started = None
        self.inhibited = False
        self.reason = "manual_lie_down"
        self.phase = "recovering"
        self.first = self.previous = self.last_good = None
        self.attempts, self.next_attempt = 0, 0.
        self.cooldown_until = now + 1.5
        self.await_reacquire = True

    def set_auto_stand(self, enabled):
        if type(enabled) is not bool:
            raise ValueError("auto-stand setting must be boolean")
        self._save(auto_stand=enabled)
        self.auto_stand = enabled
        self.stand_first = self.stand_previous = None

    def _save(self, inhibited=None, reason=None, auto_stand=None):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp = self.path.with_suffix(".tmp")
        with temp.open("w") as f:
            json.dump({"inhibited": self.inhibited if inhibited is None else inhibited,
                       "reason": self.reason if reason is None else reason,
                       "auto_stand": self.auto_stand if auto_stand is None else auto_stand}, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp, self.path)

    def status(self):
        return {"enabled": self.enabled, "exclusive_control": self.exclusive,
                "inhibited": self.inhibited, "phase": self.phase, "reason": self.reason,
                "mode_attempts": self.attempts, "acquire_seconds": self.acquire_s,
                "lost_seconds": self.lost_s, "auto_stand": self.auto_stand,
                "stand_pending": self.stand_started is not None,
                "stand_target": self.stand_input}

    def stand_step(self, now, state, session, *, target_ok, pair_at, active, target_reason=None):
        """Stable bound dual-station target may request one stand from rest."""
        permitted = ((self.auto_stand or self.stand_started is not None)
                     and self.enabled and self.exclusive and not self.inhibited
                     and not active and now >= self.cooldown_until and not self.await_reacquire)
        fresh = (target_ok and type(pair_at) in (int, float) and math.isfinite(pair_at)
                 and 0 <= now-pair_at <= .3)
        if not permitted:
            self.stand_first = self.stand_previous = self.stand_started = None
            session.cancel_stand()
            return False
        if self.stand_started is not None:
            if not fresh and session.stand_status() == "queued" and session.cancel_queued_stand():
                self.stand_started = self.stand_first = self.stand_previous = None
                self.phase, self.reason = "waiting_tag", target_reason or "stand_waiting_dual_tag"
                return True
            # The tag can disappear briefly while the dog rises: its body and
            # bracelet angle change, and the two-anchor pair may be unavailable
            # during that transition.  Keep the one-shot request alive while
            # waiting for posture feedback; only robot safety faults, a failed
            # request, or the transaction timeout should inhibit auto-follow.
            failure = state.stand_blocker(now, require_lying=False)
            result = session.stand_status()
            if not failure and result not in ("queued", "sent"):
                failure = "stand_request_failed"
            if not failure and now-self.stand_started >= 15.:
                failure = "stand_feedback_timeout"
            if failure:
                session.cancel_stand()
                self.stand_started = self.stand_first = self.stand_previous = None
                self.inhibit(failure)
                return True
            self.phase, self.reason = "standing", "waiting_stand_feedback"
            if state.motion == 17 and state.motion_at > self.stand_started:
                session.cancel_stand()
                self.stand_started = self.stand_first = self.stand_previous = None
                self.first = self.previous = None  # Reacquire after the posture changes.
                self.stand_completed_at = now
                self.attempts, self.next_attempt = 0, 0.
                self.phase, self.reason = "acquiring", "stand_complete"
            return True
        if state.motion not in (0, 4):
            self.stand_first = self.stand_previous = None
            return False
        blocker = state.stand_blocker(now)
        if not fresh or blocker:
            self.stand_first = self.stand_previous = None
            self.phase = "waiting_robot" if blocker else "waiting_tag"
            self.reason = blocker or target_reason or "stand_waiting_dual_tag"
            return True
        # Ages are rounded to 0.1 ms in telemetry. Reconstructing the same
        # frame's timestamp can wobble backwards; it must neither reset nor
        # advance acquisition. A real backwards jump/gap starts a new epoch.
        if self.stand_previous is None or pair_at < self.stand_previous-.001 or pair_at-self.stand_previous > .3:
            self.stand_first = pair_at
            self.stand_previous = pair_at
        elif pair_at > self.stand_previous+.001:
            self.stand_previous = pair_at
        pair_at = self.stand_previous
        self.phase, self.reason = "acquiring", "acquiring_tag_for_stand"
        if pair_at-self.stand_first < self.acquire_s:
            return True
        session.confirm_test_control(now)
        ok, reason = session.request_stand(now)
        if ok:
            self.stand_completed_at = None
            self.stand_started = now
            self.phase, self.reason = "standing", "stand_requested"
        else:
            self.stand_first = self.stand_previous = None
            self.phase, self.reason = "waiting_robot", reason
        return True

    def step(self, now, *, target_ok, pair_at, active, robot_ready,
             prepare_blocker, mode, assist_status):
        if not self.enabled or not self.exclusive:
            self.phase, self.reason = "disabled", "auto_permission_disabled"
            return None
        if self.inhibited:
            self.phase = "inhibited"
            return None
        if now < self.cooldown_until:
            self.phase, self.reason = "waiting_tag", "handover_cooldown"
            return None
        if self.await_reacquire:
            # Do not restart on the same still-valid frame after a failed
            # turn/search or manual lie-down. A real gap (no walking target and
            # no standing bracelet pair) starts a new acquisition epoch.
            stand_pair = self.stand_input.get("pair_at")
            stand_present = (self.stand_input.get("ready") is True
                             and type(stand_pair) in (int, float) and math.isfinite(stand_pair)
                             and 0 <= now-stand_pair <= .3)
            if not stand_present and (not target_ok or type(pair_at) not in (int, float) or not math.isfinite(pair_at)):
                if now >= self.cooldown_until:
                    self.await_reacquire = False
                    self.phase, self.reason = "waiting_tag", "waiting_tag"
                else:
                    self.phase, self.reason = "recovering", "waiting_reacquisition"
            else:
                self.phase, self.reason = "recovering", "waiting_reacquisition"
            return None
        if active:
            self.stand_completed_at = None
            self.first = self.previous = None
            self.phase, self.reason = "following", "following"
            if target_ok:
                self.last_good = now
            elif self.last_good is not None and now-self.last_good >= self.lost_s:
                self.first = self.previous = None
                self.attempts = 0
                self.phase, self.reason = "waiting_tag", "auto_target_lost"
                return "stop_wait"
            return None
        fresh = (target_ok and type(pair_at) in (int, float) and math.isfinite(pair_at)
                 and 0 <= now-pair_at <= .3)
        # After our own completed stand, prepare the selected chassis mode in
        # parallel with walking-target acquisition. Require a new bound dual
        # bracelet pair after the posture change, and keep this handoff bounded.
        # This only permits mode preparation; the full walking acquisition and
        # robot readiness checks below still gate starting the follower.
        stand_pair = self.stand_input.get("pair_at")
        prepare_after_stand = (self.stand_completed_at is not None
            and 0 <= now-self.stand_completed_at <= 10.
            and self.stand_input.get("ready") is True
            and type(stand_pair) in (int, float) and math.isfinite(stand_pair)
            and self.stand_completed_at < stand_pair <= now
            and now-stand_pair <= .3)
        if not fresh:
            self.first = self.previous = None
            self.acquire_samples = 0
        else:
            # Rounded telemetry can reconstruct the same pair slightly earlier.
            # Only new pairs count; jitter must not reset or advance acquisition.
            if self.previous is None or pair_at < self.previous-.001 or pair_at-self.previous > .3:
                self.first = pair_at
                self.previous = pair_at
                self.acquire_samples = 1
            elif pair_at > self.previous+.001:
                self.previous = pair_at
                self.acquire_samples += 1
        # Walking target validation has already enforced its own settling and
        # geometry checks. After our stand, avoid another full second of serial
        # waiting, but still require three advancing valid dual-station pairs.
        post_stand = (self.stand_completed_at is not None
                      and 0 <= now-self.stand_completed_at <= 30.
                      and self.first is not None and self.first > self.stand_completed_at)
        required_s = min(self.acquire_s, .2) if post_stand else self.acquire_s
        acquired = (fresh and self.previous-self.first+1e-9 >= required_s
                    and (not post_stand or self.acquire_samples >= 3))
        if not acquired and not prepare_after_stand:
            self.phase, self.reason = ("acquiring", "acquiring_tag") if fresh else ("waiting_tag", "waiting_tag")
            return None
        if acquired:
            self.last_good = now
        if mode not in (0, 2):
            self.phase, self.reason = "waiting_robot", "unsupported_mode_or_gait"
            return None
        if assist_status in ("queued", "awaiting_feedback"):
            self.phase, self.reason = "preparing", (
                "waiting_auxiliary_feedback" if self.follow_mode == 2 else "waiting_normal_feedback")
            return None
        if robot_ready:
            if not acquired:
                self.phase, self.reason = ("acquiring", "acquiring_tag") if fresh else ("waiting_tag", "waiting_tag")
                return None
            self.stand_completed_at = None
            self.phase, self.reason = "starting", "starting_follow"
            return "start"
        if prepare_blocker:
            self.phase, self.reason = "waiting_robot", prepare_blocker
            return None
        if now < self.next_attempt:
            return None
        if self.attempts >= 2:
            # Repeated mode negotiation is a bounded wait, not a permanent
            # lock. A fresh target gap starts the next acquisition epoch.
            self.attempts = 0
            self.cooldown_until = now + 10.
            self.await_reacquire = True
            self.phase, self.reason = "recovering", "auto_mode_retry_wait"
            return None
        self.attempts += 1
        self.next_attempt = now+5.
        self.phase, self.reason = "preparing", (
            "requesting_auxiliary_mode" if self.follow_mode == 2 else "requesting_normal_mode")
        return "prepare"
