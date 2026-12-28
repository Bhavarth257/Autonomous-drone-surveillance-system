import math

import numpy as np
import pytest

from follow_perception.projection import box_to_ground, intrinsics, pixel_to_ground, rotate
from follow_perception.selector import TargetSelector, appearance_distance
from follow_perception.tracker import Detection, MultiPersonTracker

CAM = intrinsics(1280, 720, 1.204)


def q_pitch(deg):
    """Camera FRD -> NED, level heading north, pitched by deg (negative = down)."""
    h = math.radians(deg) / 2
    return [math.cos(h), 0.0, math.sin(h), 0.0]


# ---------------------------------------------------------------- projection
def test_centre_ray_hits_ground_at_expected_distance():
    # 5 m up, looking 45 deg down: the centre pixel is 5 m ahead.
    n, e = pixel_to_ground(640, 360, CAM, q_pitch(-45), [0, 0, -5])
    assert n == pytest.approx(5.0, abs=1e-6)
    assert e == pytest.approx(0.0, abs=1e-6)


def test_ray_above_horizon_is_rejected():
    assert pixel_to_ground(640, 360, CAM, q_pitch(10), [0, 0, -5]) is None


def test_pixel_right_of_centre_lands_east():
    _, e = pixel_to_ground(900, 360, CAM, q_pitch(-45), [0, 0, -5])
    assert e > 0.5


def test_yawed_camera_projects_in_world_frame():
    # Heading east, level: yaw 90 deg then pitch -45 deg.
    qy = [math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)]
    qp = q_pitch(-45)
    w1, x1, y1, z1 = qy
    w2, x2, y2, z2 = qp
    q = [w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
         w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2]
    n, e = pixel_to_ground(640, 360, CAM, q, [10, 20, -5])
    assert n == pytest.approx(10.0, abs=1e-6)
    assert e == pytest.approx(25.0, abs=1e-6)


def test_box_cut_off_at_the_bottom_is_rejected():
    assert box_to_ground((640, 650, 80, 200), 720, CAM, q_pitch(-45), [0, 0, -5]) is None
    assert box_to_ground((640, 300, 80, 200), 720, CAM, q_pitch(-45), [0, 0, -5]) is not None


def test_rotate_identity():
    assert rotate([1, 0, 0, 0], [1, 2, 3]) == pytest.approx([1, 2, 3])


# ------------------------------------------------------------------- tracker
def run_tracker(tracker, positions_fn, t0, t1, rate=10.0):
    t = t0
    while t < t1:
        tracker.update([Detection(p, 10.0) for p in positions_fn(t)], t)
        t += 1.0 / rate
    return t


def test_track_estimates_velocity():
    tr = MultiPersonTracker()
    run_tracker(tr, lambda t: [(1.5 * t, 0.0)], 0.0, 6.0)
    assert len(tr.confirmed()) == 1
    assert tr.confirmed()[0].vel[0] == pytest.approx(1.5, abs=0.1)


def test_tracks_keep_identity_when_two_people_cross():
    tr = MultiPersonTracker()
    # Crossing with a 0.8 m lateral offset, 1.3 m/s each, opposite directions
    a = lambda t: (1.3 * (t - 5), 0.0)
    b = lambda t: (-1.3 * (t - 5), 0.8)
    run_tracker(tr, lambda t: [a(t), b(t)], 0.0, 10.0)
    assert len(tr.confirmed()) == 2
    by_id = sorted(tr.confirmed(), key=lambda x: x.id)
    assert by_id[0].pos[1] < 0.4 and by_id[1].pos[1] > 0.4  # lanes preserved
    assert by_id[0].pos[0] > 3 and by_id[1].pos[0] < -3     # kept going


def test_track_coasts_then_dies():
    tr = MultiPersonTracker()
    t = run_tracker(tr, lambda t: [(0.0, 0.0)], 0.0, 2.0)
    tr.update([], t + 1.0)
    assert len(tr.tracks) == 1
    tr.update([], t + 3.0)
    assert len(tr.tracks) == 0


# ------------------------------------------------------------------ selector
def simulate(selector, people, gps, t0, t1, gps_bias=(0.0, 0.0), tracker=None):
    """10 Hz detections of `people` (fns of t), 1 Hz fixes of gps(t) + bias."""
    tracker = tracker or MultiPersonTracker()
    t, next_fix = t0, t0
    while t < t1:
        tracker.update([Detection(p(t), 10.0) for p in people], t)
        selector.after_tracking(tracker)
        if t >= next_fix:
            selector.on_gps(t, np.array(gps(t)) + np.array(gps_bias), tracker)
            next_fix += 1.0
        t += 0.1
    return tracker


def track_near(tracker, pos):
    return min(tracker.tracks, key=lambda tr: np.linalg.norm(tr.pos - np.array(pos)))


def test_locks_on_the_only_person_near_gps():
    s = TargetSelector()
    target = lambda t: (0.0, 0.0)
    tr = simulate(s, [target], target, 0.0, 9.0, gps_bias=(2.0, -1.0))
    assert s.target_id == track_near(tr, (0, 0)).id


def test_no_lock_when_nobody_matches_gps():
    s = TargetSelector()
    person = lambda t: (30.0, 0.0)
    simulate(s, [person], lambda t: (0.0, 0.0), 0.0, 8.0)
    assert s.target_id == -1


def test_no_lock_before_the_displacement_test_has_run():
    s = TargetSelector()
    target = lambda t: (0.0, 0.0)
    simulate(s, [target], target, 0.0, 4.0)  # plenty of fixes, too little history
    assert s.target_id == -1


def test_no_instant_lock_on_a_stranger_after_a_relocation():
    # GPS relocates (held out, then accepted) to where a stranger is standing;
    # the old scores must not carry over and the new position needs fresh proof.
    s = TargetSelector()
    stranger = lambda t: (30.0, 0.0)
    gps = lambda t: (0.0, 0.0) if t < 8.0 else (30.0, 0.0)
    tr = MultiPersonTracker()
    simulate(s, [stranger], gps, 0.0, 16.5, tracker=tr)  # just after the 8 s hold ends
    assert s.target_id == -1


def test_refuses_to_guess_between_two_still_people_at_the_fix():
    s = TargetSelector()
    a = lambda t: (-1.0, 0.0)
    b = lambda t: (1.0, 0.0)
    simulate(s, [a, b], lambda t: (0.0, 0.0), 0.0, 8.0)
    assert s.target_id == -1
    assert 'ambiguous' in s.status


def test_motion_picks_the_target_among_identical_people_despite_gps_bias():
    # The look-alike is closer to the biased fix, but the GPS moves like the target.
    s = TargetSelector()
    target = lambda t: (1.4 * t, 0.0)
    lookalike = lambda t: (1.4 * 3, 4.0)  # standing still beside the target's path
    tr = simulate(s, [target, lookalike], target, 0.0, 12.0, gps_bias=(0.0, 3.0))
    assert s.target_id == track_near(tr, target(12.0)).id


def test_lock_survives_a_gps_jump():
    s = TargetSelector()
    target = lambda t: (0.0, 0.0)
    gps = lambda t: (10.0, 8.0) if 8.0 <= t < 11.0 else (0.0, 0.0)  # 3 s, ~13 m
    # Long enough to cover the jump leaving the 5 s displacement window too.
    tr = simulate(s, [target], gps, 0.0, 30.0)
    assert s.target_id == track_near(tr, (0, 0)).id


def test_lock_survives_a_gps_jump_while_walking():
    s = TargetSelector()
    target = lambda t: (1.4 * t, 0.0)
    gps = lambda t: (1.4 * t + 7.0, 7.0) if 12.0 <= t < 15.0 else target(t)
    tr = simulate(s, [target], gps, 0.0, 32.0)
    assert s.target_id == track_near(tr, target(32.0)).id


def test_jump_is_not_used_as_the_gps_estimate():
    s = TargetSelector()
    target = lambda t: (0.0, 0.0)
    gps = lambda t: (9.0, 0.0) if t >= 8.0 else (0.0, 0.0)
    tr = simulate(s, [target], gps, 0.0, 10.5)
    pos, _ = s.gps_estimate(10.5)
    assert np.linalg.norm(pos) < 1.0  # still the pre-jump position


def test_persistent_shift_is_accepted_as_a_real_move():
    s = TargetSelector()
    target = lambda t: (0.0, 0.0)
    gps = lambda t: (9.0, 0.0) if t >= 8.0 else (0.0, 0.0)
    simulate(s, [target], gps, 0.0, 20.0)
    pos, _ = s.gps_estimate(20.0)
    assert np.linalg.norm(pos - np.array([9.0, 0.0])) < 1.0


def test_wrong_lock_is_dropped_when_gps_walks_away():
    s = TargetSelector()
    still = lambda t: (0.0, 0.0)
    gps = lambda t: (0.0, 0.0) if t < 9.0 else (2.0 * (t - 9.0), 0.0)
    tr = MultiPersonTracker()
    simulate(s, [still], gps, 0.0, 9.0, tracker=tr)
    assert s.target_id >= 0
    simulate(s, [still], gps, 9.0, 28.0, tracker=tr)
    assert s.target_id == -1


def test_lock_lost_with_the_track():
    s = TargetSelector()
    target = lambda t: (0.0, 0.0)
    tr = simulate(s, [target], target, 0.0, 9.0)
    assert s.target_id >= 0
    simulate(s, [], target, 9.0, 12.5, tracker=tr)
    assert s.target_id == -1


def test_reacquire_rejects_someone_who_looks_different():
    s = TargetSelector()
    target = lambda t: (0.0, 0.0)
    tr = MultiPersonTracker()
    t = 0.0
    white = np.array([1.0, 0.0])
    red = np.array([0.0, 1.0])
    while t < 9.0:
        tr.update([Detection(target(t), 10.0, appearance=white)], t)
        s.after_tracking(tr)
        if abs(t - round(t)) < 0.05:
            s.on_gps(t, np.array(target(t)), tr)
        t += 0.1
    assert s.target_id >= 0
    tr.tracks.clear()
    s.after_tracking(tr)
    assert s.target_id == -1
    while t < 20.0:
        tr.update([Detection(target(t), 10.0, appearance=red)], t)
        s.after_tracking(tr)
        if abs(t - round(t)) < 0.05:
            s.on_gps(t, np.array(target(t)), tr)
        t += 0.1
    assert s.target_id == -1  # right place, wrong person


def test_appearance_distance_bounds():
    a = np.array([1.0, 0.0])
    b = np.array([0.0, 1.0])
    assert appearance_distance(a, a) == pytest.approx(0.0)
    assert appearance_distance(a, b) == pytest.approx(1.0)
    assert appearance_distance(None, b) == 0.0


# ------------------------------------------------------------ operator choice
def test_operator_can_lock_a_person_the_gps_cannot_pick():
    s = TargetSelector()
    a = lambda t: (-1.0, 0.0)
    b = lambda t: (1.0, 0.0)
    tr = simulate(s, [a, b], lambda t: (0.0, 0.0), 0.0, 8.0)
    assert s.target_id == -1  # ambiguous
    pick = track_near(tr, (1.0, 0.0))
    ok, _ = s.select(pick.id, tr)
    assert ok and s.target_id == pick.id and s.manual


def test_operator_lock_ignores_a_disagreeing_gps():
    s = TargetSelector()
    still = lambda t: (0.0, 0.0)
    gps = lambda t: (0.0, 0.0) if t < 9.0 else (2.0 * (t - 9.0), 0.0)
    tr = simulate(s, [still], gps, 0.0, 2.0)
    s.select(track_near(tr, (0, 0)).id, tr)
    simulate(s, [still], gps, 2.0, 28.0, tracker=tr)  # GPS walks away; an automatic lock drops
    assert s.target_id == track_near(tr, (0, 0)).id


def test_operator_lock_ends_with_the_track():
    s = TargetSelector()
    still = lambda t: (0.0, 0.0)
    tr = simulate(s, [still], still, 0.0, 2.0)
    s.select(track_near(tr, (0, 0)).id, tr)
    statuses = []
    t = 2.0
    while t < 6.0:  # no detections: the track coasts, then dies
        tr.update([], t)
        s.after_tracking(tr)
        statuses.append(s.status)
        t += 0.1
    assert s.target_id == -1 and not s.manual
    assert any(st.startswith("operator's choice lost") for st in statuses)


def test_unknown_track_cannot_be_selected():
    s = TargetSelector()
    tr = MultiPersonTracker()
    ok, msg = s.select(7, tr)
    assert not ok and s.target_id == -1


def test_release_hands_back_to_the_gps():
    s = TargetSelector()
    a = lambda t: (-1.0, 0.0)
    b = lambda t: (1.0, 0.0)
    tr = simulate(s, [a, b], lambda t: (0.0, 0.0), 0.0, 8.0)
    s.select(track_near(tr, (1.0, 0.0)).id, tr)
    s.release()
    assert s.target_id == -1 and not s.manual
    simulate(s, [a, b], lambda t: (0.0, 0.0), 8.0, 12.0, tracker=tr)
    assert s.target_id == -1  # still ambiguous by GPS alone


def test_release_restores_the_gps_targets_appearance():
    s = TargetSelector()
    white, red = np.array([1.0, 0.0]), np.array([0.0, 1.0])
    tr = MultiPersonTracker()
    t = 0.0
    while t < 9.0:  # GPS locks onto the person in white
        tr.update([Detection((0.0, 0.0), 10.0, appearance=white),
                   Detection((8.0, 0.0), 10.0, appearance=red)], t)
        s.after_tracking(tr)
        if abs(t - round(t)) < 0.05:
            s.on_gps(t, np.array([0.0, 0.0]), tr)
        t += 0.1
    assert s.target_id == track_near(tr, (0, 0)).id
    s.select(track_near(tr, (8, 0)).id, tr)   # operator picks the person in red...
    s.release()                               # ...then hands back
    assert appearance_distance(s.template, white) < 0.1


def test_losing_the_operators_pick_goes_back_to_the_gps_targets_appearance():
    s = TargetSelector()
    white, red = np.array([1.0, 0.0]), np.array([0.0, 1.0])
    tr = MultiPersonTracker()
    t = 0.0
    while t < 9.0:
        tr.update([Detection((0.0, 0.0), 10.0, appearance=white),
                   Detection((8.0, 0.0), 10.0, appearance=red)], t)
        s.after_tracking(tr)
        if abs(t - round(t)) < 0.05:
            s.on_gps(t, np.array([0.0, 0.0]), tr)
        t += 0.1
    s.select(track_near(tr, (8, 0)).id, tr)
    while t < 13.0:  # the picked person walks out of view
        tr.update([Detection((0.0, 0.0), 10.0, appearance=white)], t)
        s.after_tracking(tr)
        t += 0.1
    assert s.target_id == -1 and not s.manual
    assert appearance_distance(s.template, white) < 0.1


def test_release_without_an_operator_pick_keeps_the_gps_lock():
    s = TargetSelector()
    target = lambda t: (0.0, 0.0)
    tr = simulate(s, [target], target, 0.0, 9.0)
    locked = s.target_id
    ok, _ = s.release()
    assert ok and s.target_id == locked
