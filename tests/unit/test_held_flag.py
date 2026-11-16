"""Held flag (grasp server -> perception): type votes are ignored for the object in the gripper,
and the flag can never stay stuck (release, failure, cancel, restart, publisher silence)."""
import json
import os
import sys
from collections import deque

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'manipulation'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'perception'))
from manipulation.held_flag import HeldFlag  # noqa: E402
from perception.held_filter import HeldFilter  # noqa: E402
from perception.tracker import Tracker  # noqa: E402
from perception import vision  # noqa: E402


# ---------------------------------------------------------------- grasp-server side
def test_flag_starts_empty_and_restart_is_empty():
    f = HeldFlag()
    f.grasping('blue_obj_2')
    assert f.holding
    f = HeldFlag()                                   # restart of the grasp server
    assert not f.holding and json.loads(f.message(1.0))['holding'] is False


@pytest.mark.parametrize('reason', ['released on the surface', 'pick did not succeed',
                                    'place finished, failed or cancelled',
                                    'grasp failed / cancelled: recovery'])
def test_flag_clears_on_release_failure_and_cancel(reason):
    f = HeldFlag()
    f.grasping('blue_obj_2')
    f.clear(reason)
    m = json.loads(f.message(5.0))
    assert not f.holding and m == {'holding': False, 'track_id': '', 'arm_busy': False, 'work': None,
                                   'released_at': None,
                                   'reason': reason, 'stamp': 5.0}


# ---------------------------------------------------------------- perception side
def msg(holding, tid='blue_obj_2'):
    return json.dumps({'holding': holding, 'track_id': tid if holding else '', 'stamp': 0})


def test_filter_follows_the_messages():
    h = HeldFilter(ttl_s=3.0)
    assert h.active(0.0) is None
    h.on_message(msg(True), 10.0)
    assert h.active(11.0) == 'blue_obj_2'
    h.on_message(msg(False), 12.0)                   # release / failure / cancel
    assert h.active(12.5) is None


def test_filter_expires_when_messages_stop():
    h = HeldFilter(ttl_s=3.0)
    h.on_message(msg(True), 10.0)
    assert h.active(12.9) == 'blue_obj_2'
    assert h.active(13.1) is None                    # grasp server crashed / stuck: votes resume


def test_filter_restart_and_bad_input():
    h = HeldFilter()
    h.on_message('not json', 1.0)
    assert h.active(1.0) is None
    h.on_message(msg(True), 10.0)
    assert h.active(5.0) is None                     # clock jumped back (sim restart)
    assert HeldFilter().active(10.0) is None         # perception restart


# ---------------------------------------------------------------- tracker behaviour
def obs(pos, otype, near=False, no_vote=None, key='blue'):
    return {'key': key, 'name': f'{key}_obj', 'position': np.array(pos, float), 'type': otype,
            'color_conf': 0.9, 'depth_valid': True, 'near_gripper': near,
            'no_type_vote': near if no_vote is None else no_vote}


VIS = lambda p: 'visible'  # noqa: E731


def held_tracker():
    t = Tracker(0.10, 20, 3.0)
    for k in range(10):
        t.update(float(k), [obs((3.0, -2.45, 0.5), 'bottle')], VIS)
    (tid,) = t.tracks
    return t, tid


def test_held_track_gets_positions_but_no_type_votes():
    t, tid = held_tracker()
    for k in range(10, 40):                          # carried: fingers cover it -> 'cylinder'
        t.update(float(k), [obs((3.0 + 0.05 * (k - 10), -2.45, 0.6), 'cylinder', near=True)],
                 VIS, held_id=tid)
    tr = t.tracks[tid]
    assert list(t.tracks) == [tid]                   # no new tracks along the way
    assert tr.object_type == 'bottle' and tr.type_confidence == 1.0
    assert tr.position[0] > 3.5                      # position followed the gripper


def test_held_track_is_not_deleted_and_votes_resume_after_release():
    t, tid = held_tracker()
    t.update(10.0, [], VIS, held_id=tid)
    t.update(20.0, [], VIS, held_id=tid)             # in view, not detected for 10 s
    assert tid in t.tracks
    for k in range(21, 25):                          # released: normal votes again
        t.update(float(k), [obs((3.0, -2.45, 0.5), 'bottle')], VIS, held_id=None)
    assert t.tracks[tid].type_votes['bottle'] == 14


def test_other_colour_near_the_gripper_is_tracked_normally():
    t, tid = held_tracker()
    t.update(10.0, [obs((3.05, -2.45, 0.5), 'box', near=True, no_vote=False, key='red')],
             VIS, held_id=tid)
    red = [x for x in t.tracks.values() if x.key == 'red']
    assert len(red) == 1 and red[0].object_type == 'box'


def test_no_type_vote_flag_without_holding():
    t = Tracker(0.10, 20, 3.0)
    t.update(0.0, [obs((1, 1, 0.5), 'bottle')], VIS)
    t.update(1.0, [obs((1, 1, 0.5), 'cylinder', near=False, no_vote=True)], VIS)
    (tr,) = t.tracks.values()
    assert tr.type_votes == {'bottle': 1} and tr.n_obs == 2


# ---------------------------------------------------------------- identity unchanged
CFG = {'bottle_min_height': 0.18, 'neck_width_ratio': 0.65, 'box_cyl_height_split': 0.11,
       'cylinder_radius_range': [0.015, 0.05]}


def visible_cylinder(radius, height, z0=0.40, cam=(2.0, 0.0, 1.1), n=1500, seed=0):
    """Camera-facing half of a cylinder standing at (3, 0, z0), with depth noise."""
    rng = np.random.default_rng(seed)
    a = rng.uniform(np.pi / 2, 3 * np.pi / 2, n)    # the half that faces a camera at -x
    z = rng.uniform(z0, z0 + height, n)
    pts = np.column_stack([3.0 + radius * np.cos(a), radius * np.sin(a), z])
    pts += rng.normal(0, 0.002, pts.shape)
    top = rng.uniform(0, 1, (n // 5, 2))            # top disc seen from above
    rr, aa = radius * np.sqrt(top[:, 0]), 2 * np.pi * top[:, 1]
    pts = np.vstack([pts, np.column_stack([3.0 + rr * np.cos(aa), rr * np.sin(aa),
                                           np.full(len(rr), z0 + height)])])
    return pts, np.array(cam)


@pytest.mark.parametrize('seed', range(5))
@pytest.mark.parametrize('cut', [0.0, 0.3])           # 0.3: lower 30 % hidden (table edge)
def test_real_cylinder_is_never_a_bottle(seed, cut):
    pts, cam = visible_cylinder(0.03, 0.12, seed=seed)  # world_generator 'cylinder'
    pts = pts[pts[:, 2] >= 0.40 + cut * 0.12]
    otype, *_ = vision.classify_object(pts, cam, CFG)
    assert otype != 'bottle'


# ---------------------------------------------------------------- M11: arm-busy path zone
from perception.held_filter import dist_to_path  # noqa: E402
sys.path.insert(0, os.path.join(ROOT, 'src', 'task_verification'))
from task_verification.verifier import verify_object  # noqa: E402


def busy_msg(busy, work=None, holding=False):
    f = HeldFlag()
    if holding:
        f.grasping('blue_obj_2')
    if busy:
        f.busy(work)
    return f


def test_arm_busy_clears_on_observe_pose_failure_and_cancel():
    for reason in ('arm back at the observe pose after placing', 'pick did not succeed (after recovery)',
                   'place finished, failed or cancelled'):
        f = busy_msg(True, [5.0, -0.4, 0.4])
        f.idle(reason)
        m = json.loads(f.message(1.0))
        assert m['arm_busy'] is False and m['work'] is None
        h = HeldFilter()
        h.on_message(f.message(1.0), 1.0)
        assert h.busy(1.5) == (False, None)


def test_arm_busy_restart_and_silence_never_block_votes():
    assert json.loads(HeldFlag().message(0.0))['arm_busy'] is False      # grasp-server restart
    h = HeldFilter(ttl_s=3.0)
    h.on_message(busy_msg(True, [1, 2, 3]).message(0.0), 10.0)
    assert h.busy(12.0) == (True, [1.0, 2.0, 3.0])
    assert h.busy(13.5) == (False, None)                                  # publisher stuck / dead
    assert HeldFilter().busy(10.0) == (False, None)                       # perception restart


def test_path_distance():
    tcp, work = (0.0, 0.0, 0.6), (1.0, 0.0, 0.4)
    assert dist_to_path((0.5, 0.0, 0.5), tcp, work) == pytest.approx(0.0)
    assert dist_to_path((0.5, 0.3, 0.5), tcp, work) == pytest.approx(0.3)
    assert dist_to_path((2.0, 0.0, 0.4), tcp, work) == pytest.approx(1.0)  # beyond the work point
    assert dist_to_path((0.0, 0.2, 0.6), tcp, None) == pytest.approx(0.2)


def test_held_votes_ignored_only_while_held():
    t, tid = held_tracker()
    t.update(10.0, [obs((3.0, -2.45, 0.6), 'cylinder', near=True)], VIS, held_id=tid)
    assert t.tracks[tid].type_votes == {'bottle': 10}                      # while held: ignored
    t.update(11.0, [obs((3.0, -2.45, 0.5), 'cylinder', near=False, no_vote=False)], VIS)
    assert t.tracks[tid].type_votes == {'bottle': 10, 'cylinder': 1}       # released: counted


def test_two_close_same_colour_objects_stay_separate_and_selectable():
    t = Tracker(0.15, 20, 3.0)                                             # assoc 0.15 m = config
    for k in range(10):
        t.update(float(k), [obs((3.00, -2.45, 0.5), 'bottle'), obs((3.18, -2.45, 0.5), 'bottle')], VIS)
    assert len(t.tracks) == 2
    objs = [{'id': x.id, 'color': 'blue', 'object_type': x.object_type, 'x': x.position[0],
             'y': x.position[1], 'z': 0.5, 'n_observations': x.n_obs, 'last_seen': 9.0,
             'first_seen': 0.0, 'position_std': 0.0, 'type_confidence': x.type_confidence,
             'color_confidence': 0.9, 'confidence': 0.9, 'depth_valid': True, 'in_view': True}
            for x in t.tracks.values()]
    task = {'action': 'pick_and_place', 'target_object': {'type': 'bottle', 'color': 'blue',
            'attributes': []}, 'destination': None}
    r = verify_object(task, objs, 10.0)
    assert r.status == 'AMBIGUOUS' and sorted(r.candidates) == sorted(x['id'] for x in objs)


# ---------------------------------------------------------------- M11b: release relocation, no fragments
def test_release_moves_the_held_track_and_keeps_its_votes():
    t, tid = held_tracker()                                    # 10 'bottle' votes at the pick spot
    assert t.relocate(tid, (5.0, -0.5, 0.5), 20.0)
    t.update(21.0, [obs((5.01, -0.52, 0.53), 'bottle', near=False, no_vote=False)], VIS)
    assert list(t.tracks) == [tid]                             # same id, no track left at the pick spot
    assert t.tracks[tid].type_votes == {'bottle': 11}
    assert not t.relocate('gone', (0, 0, 0), 22.0)


def test_release_message_is_applied_once():
    f = HeldFlag()
    f.grasping('blue_obj_3')
    f.clear('released on the surface', released_at=[5.0, -0.5, 0.5])
    h = HeldFilter()
    for k in range(3):                                         # republished every second
        h.on_message(f.message(float(k)), float(k))
    assert h.pop_release() == ('blue_obj_3', [5.0, -0.5, 0.5])
    assert h.pop_release() is None
    f.grasping('blue_obj_9')                                   # a later grasp starts clean
    assert json.loads(f.message(5.0))['released_at'] is None


def test_no_new_track_where_the_arm_works_but_existing_tracks_update():
    t, tid = held_tracker()
    o = obs((3.0, -2.25, 0.55), 'cylinder', near=False, no_vote=True)
    o['no_new_track'] = True
    t.update(10.0, [o], VIS)
    assert list(t.tracks) == [tid]                             # fragment 0.2 m away: not created
    o2 = obs((3.01, -2.45, 0.5), 'bottle', near=False, no_vote=True)
    o2['no_new_track'] = True
    t.update(11.0, [o2], VIS)
    assert t.tracks[tid].n_obs == 11                           # existing track still updated


# ---------------------------------------------------------------- M11: duplicate surfaces
def test_duplicate_surface_tracks_merge_but_separate_surfaces_do_not():
    t = Tracker(0.6, 5, 4.0, id_prefix='surface_')
    a = {'key': 'placement_area', 'name': 'placement_area', 'position': np.array([5.15, -0.41, 0.4]),
         'depth_valid': True}
    b = dict(a, position=np.array([5.16, -0.42, 0.4]))     # same area seen as two regions in one frame
    t.update(0.0, [a, b], VIS)
    assert len(t.tracks) == 2
    assert len(t.merge_duplicates(0.30)) == 1 and len(t.tracks) == 1
    (s,) = t.tracks.values()
    assert s.n_obs == 2
    t2 = Tracker(0.6, 5, 4.0, id_prefix='surface_')       # two real tables 5 m apart stay two
    t2.update(0.0, [dict(a, key='table', position=np.array([3.0, -2.6, 0.4])),
                    dict(a, key='table', position=np.array([3.6, 2.4, 0.4]))], VIS)
    assert t2.merge_duplicates(0.30) == [] and len(t2.tracks) == 2


def test_object_tracks_2cm_apart_merge_but_18cm_apart_stay_separate():
    t = Tracker(0.15, 20, 3.0)
    for k in range(5):
        t.update(float(k), [obs((2.80, -2.46, 0.5), 'bottle', key='red')], VIS)
    t.update(5.0, [obs((2.80, -2.46, 0.5), 'bottle', key='red'),
                   obs((2.79, -2.44, 0.41), 'cylinder', key='red')], VIS)   # partly occluded split
    assert len(t.tracks) == 2
    assert len(t.merge_duplicates(0.045)) == 1 and len(t.tracks) == 1
    (tr,) = t.tracks.values()
    assert tr.object_type == 'bottle'
    t2 = Tracker(0.15, 20, 3.0)
    for k in range(5):
        t2.update(float(k), [obs((3.00, -2.45, 0.5), 'bottle'), obs((3.18, -2.45, 0.5), 'bottle')], VIS)
    assert t2.merge_duplicates(0.045) == [] and len(t2.tracks) == 2
