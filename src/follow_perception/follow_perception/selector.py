"""
selector.py — decide which tracked person is the target, from their GPS.

Each fix scores every confirmed track on two errors:
  position      how far the track is from the fix (GPS error is ~3 m);
  displacement  how differently the track and the GPS moved over the last
                DISP_WINDOW_S. The GPS error drifts slowly, so it cancels here:
                someone walking somewhere else cannot match, however close
                they stand or however alike they look.

Phone GPS occasionally jumps several metres for a few seconds; such fixes are
held out and never scored, so a jump cannot break a correct lock.

A lock needs one clear winner, proven by the displacement test too: being
the only person near the fix is not evidence. It is never guessed. Once locked, the lock
follows the track, and is dropped if the track disappears or stops agreeing
with the GPS. Appearance only ever vetoes a candidate on re-acquisition.

The operator can pick a track instead (select): that lock ignores the GPS
and holds until the track is lost or the operator hands back (release).
Either way the selector then goes back to matching the GPS, looking for
the person the operator picked.
"""
import numpy as np

POS_SIGMA_M = 4.0
DISP_SIGMA_M = 1.5
DISP_WINDOW_S = 5.0
COST_CAP = 30.0         # one bad fix (a GPS jump) can't sink a track alone
SCORE_ALPHA = 0.3       # EMA weight of each new fix
GATE_M = 15.0           # candidates must be this close to the fix
MIN_EVALS = 3           # displacement-tested fixes a track needs before it can be locked
LOCK_SCORE = 3.0        # winner's score must be below this...
LOCK_MARGIN = 1.5       # ...and this much better than the runner-up
UNLOCK_SCORE = 12.0     # locked track scoring worse than this...
UNLOCK_EVALS = 4        # ...for this many fixes in a row loses the lock
MAX_APPEARANCE_DIST = 0.55
MAX_GPS_AGE_S = 3.0
GPS_VEL_ALPHA = 0.3
JUMP_M = 5.0            # a fix this far from where the GPS track predicts is a jump...
JUMP_HOLD_S = 8.0       # ...held out unless it persists this long (a real relocation)


def appearance_distance(a, b):
    """Bhattacharyya distance between normalised histograms: 0 same, 1 disjoint."""
    if a is None or b is None:
        return 0.0
    return float(np.sqrt(max(0.0, 1.0 - float(np.sum(np.sqrt(a * b))))))


class TargetSelector:
    def __init__(self):
        self.target_id = -1
        self.status = 'waiting for GPS'
        self.template = None     # target appearance, enrolled at lock
        self.gps_history = []    # (t, north, east)
        self.gps_vel = np.zeros(2)
        self.last_rx = None      # time of the latest fix, even a held-out one
        self.jump_since = None   # when the current run of held-out fixes began
        self.manual = False      # target chosen by the operator, not by the GPS
        self.gps_template = None # appearance from the GPS lock, kept while the operator overrides
        self._bad_evals = 0

    # ------------------------------------------------------------------ GPS
    def on_gps(self, t, pos, tracker):
        """Handle a fix (NED) and re-score the tracks. Call once per fix."""
        pos = np.asarray(pos, dtype=float)
        self.last_rx = t
        if self._is_jump(t, pos):
            return
        if not self.gps_history:      # first fix, or a relocation restarted the track
            for tr in tracker.tracks:
                tr.gps_score, tr.gps_evals = None, 0
        if self.gps_history:
            t0, n0, e0 = self.gps_history[-1]
            if t > t0:
                v = (pos - np.array([n0, e0])) / (t - t0)
                self.gps_vel = (1 - GPS_VEL_ALPHA) * self.gps_vel + GPS_VEL_ALPHA * v
        self.gps_history.append((t, float(pos[0]), float(pos[1])))
        self.gps_history = [h for h in self.gps_history if t - h[0] <= DISP_WINDOW_S + 2.0]

        for tr in tracker.confirmed():
            cost, tested = self._cost(tr, t, pos)
            tr.gps_score = cost if tr.gps_score is None else (1 - SCORE_ALPHA) * tr.gps_score + SCORE_ALPHA * cost
            tr.gps_evals += 1 if tested else 0

        if self.target_id >= 0:
            self._check_lock(tracker)
        if self.target_id < 0:
            self._try_lock(tracker, pos)

    def _is_jump(self, t, pos):
        """True while this fix should be held out as a jump."""
        if not self.gps_history:
            return False
        t0, n0, e0 = self.gps_history[-1]
        predicted = np.array([n0, e0]) + self.gps_vel * (t - t0)
        if np.linalg.norm(pos - predicted) <= JUMP_M:
            self.jump_since = None
            return False
        if self.jump_since is None:
            self.jump_since = t
        if t - self.jump_since < JUMP_HOLD_S:
            return True
        # Persisted: the person really is somewhere else. Start the GPS track over.
        self.jump_since = None
        self.gps_history = []
        self.gps_vel = np.zeros(2)
        return False

    def _cost(self, tr, t, pos):
        cur = tr.position_at(t)
        if cur is None:
            cur = tr.pos
        cost = float(np.sum((cur - pos) ** 2)) / POS_SIGMA_M**2
        tested = False

        past_fix = min(self.gps_history, key=lambda h: abs(h[0] - (t - DISP_WINDOW_S)))
        if abs(past_fix[0] - (t - DISP_WINDOW_S)) < 1.0:
            past_tr = tr.position_at(past_fix[0])
            if past_tr is not None:
                d_gps = pos - np.array(past_fix[1:])
                cost += float(np.sum(((cur - past_tr) - d_gps) ** 2)) / DISP_SIGMA_M**2
                tested = True
        return min(cost, COST_CAP), tested

    # ----------------------------------------------------------------- lock
    def _try_lock(self, tracker, pos):
        cands = []
        for tr in tracker.confirmed():
            if tr.gps_score is None or tr.gps_evals < MIN_EVALS:
                continue
            if np.linalg.norm(tr.pos - pos) > GATE_M:
                continue
            if self.template is not None and \
                    appearance_distance(self.template, tr.appearance) > MAX_APPEARANCE_DIST:
                continue
            cands.append(tr)
        if not cands:
            self.status = 'no candidate near the GPS fix'
            return
        cands.sort(key=lambda tr: tr.gps_score)
        best = cands[0]
        if best.gps_score > LOCK_SCORE:
            self.status = f'best candidate does not match GPS (score {best.gps_score:.1f})'
            return
        if len(cands) > 1 and cands[1].gps_score - best.gps_score < LOCK_MARGIN:
            self.status = f'ambiguous: tracks {best.id} and {cands[1].id} both match GPS'
            return
        self.target_id = best.id
        self._bad_evals = 0
        if self.template is None:
            self.template = best.appearance
        self.status = f'locked on track {best.id}'

    def _check_lock(self, tracker):
        tr = tracker.get(self.target_id)
        if tr is None:
            self.unlock('target track lost')
            return
        if self.manual:
            return  # the operator overrode the GPS: only losing the track ends it
        self._bad_evals = self._bad_evals + 1 if (tr.gps_score or 0.0) > UNLOCK_SCORE else 0
        if self._bad_evals >= UNLOCK_EVALS:
            self.unlock(f'track {tr.id} stopped matching GPS')

    def unlock(self, why):
        was_manual = self.manual
        if was_manual:
            why = "operator's choice lost: " + why
        self.target_id = -1
        self.manual = False
        self.status = why
        if was_manual:
            # Back to matching the GPS: look for the person the GPS lock enrolled.
            self.template = self.gps_template

    # ------------------------------------------------------------- operator
    def select(self, track_id, tracker):
        """Lock onto a confirmed track on the operator's word. Returns (ok, message)."""
        tr = tracker.get(track_id)
        if tr is None or tr not in tracker.confirmed():
            return False, f'no track {track_id} in view'
        if not self.manual:
            self.gps_template = self.template
        self.target_id = tr.id
        self.manual = True
        self._bad_evals = 0
        # The operator says this is the person: re-acquisition must look like them.
        self.template = tr.appearance
        self.status = f'operator locked track {tr.id}'
        return True, self.status

    def release(self):
        """Hand target choice back to the GPS match. Returns (ok, message)."""
        if not self.manual:
            return True, 'already following the GPS match'
        self.target_id = -1
        self.manual = False
        self._bad_evals = 0
        # Look for the person the GPS lock enrolled, not the one the operator picked.
        self.template = self.gps_template
        self.status = 'automatic: matching the GPS'
        return True, self.status

    def after_tracking(self, tracker):
        """Call after every tracker update: notices a lost track immediately."""
        if self.target_id >= 0 and tracker.get(self.target_id) is None:
            self.unlock('target track lost')

    # --------------------------------------------------------------- output
    def gps_estimate(self, now):
        """Latest accepted fix and velocity, or None once fixes stop arriving."""
        if not self.gps_history or now - self.last_rx > MAX_GPS_AGE_S:
            return None
        return np.array(self.gps_history[-1][1:]), self.gps_vel
