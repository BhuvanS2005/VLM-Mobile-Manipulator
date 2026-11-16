"""Unit tests: task state machine, language normalisation/grounding (no LLM), tracker, vision."""
import os
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
for pkg in ('task_planning', 'language_understanding', 'perception'):
    sys.path.insert(0, os.path.join(ROOT, 'src', pkg))
from language_understanding.schema import postprocess, rule_extract, validate  # noqa: E402
from perception import vision  # noqa: E402
from perception.tracker import Tracker  # noqa: E402
from task_planning.state_machine import IllegalTransition, TaskStateMachine  # noqa: E402


# ---------------------------------------------------------------- state machine
def test_happy_path_to_task_valid():
    sm = TaskStateMachine()
    for s in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'VERIFYING_DESTINATION', 'TASK_VALID']:
        sm.transition(s)
    assert sm.motion_allowed


@pytest.mark.parametrize('target', ['NAVIGATING', 'MANIPULATING', 'APPROACHING', 'PLACING'])
def test_no_motion_before_task_valid(target):
    sm = TaskStateMachine()
    for s in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT']:
        sm.transition(s)
    with pytest.raises(IllegalTransition):
        sm.transition(target)
    assert not sm.motion_allowed


def test_invalid_task_is_terminal_and_blocks_motion():
    sm = TaskStateMachine()
    for s in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'TASK_INVALID']:
        sm.transition(s)
    with pytest.raises(IllegalTransition):
        sm.transition('NAVIGATING')
    sm.transition('RECEIVED')            # a new command may start
    assert not sm.verified


def test_completed_only_after_placing():
    sm = TaskStateMachine()
    for s in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'TASK_VALID']:
        sm.transition(s)
    with pytest.raises(IllegalTransition):
        sm.transition('COMPLETED')


def test_new_command_after_unexecuted_task_valid():
    sm = TaskStateMachine()
    for s in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'TASK_VALID', 'RECEIVED']:
        sm.transition(s)
    assert not sm.verified and not sm.motion_allowed


def test_cancel_from_any_active_state():
    sm = TaskStateMachine()
    sm.transition('RECEIVED')
    sm.transition('INTERPRETING')
    sm.transition('CANCELLED')
    assert sm.terminal


# ---------------------------------------------------------------- language (no LLM)
def llm(otype=None, color=None, dest=None, action='pick_and_place', status='ok'):
    return {'action': action,
            'target_object': {'type': otype, 'color': color, 'attributes': []} if otype or color else None,
            'destination': {'type': dest, 'attributes': []} if dest else None,
            'required_manipulation': 'none', 'verification_requirements': [], 'status': status,
            'clarification': None}


def test_valid_command_normalised():
    t, issues = postprocess(llm('bottle', 'red', 'placement area'),
                            'Pick up the red bottle and put it in the placement area')
    assert t['status'] == 'ok' and t['target_object'] == {'type': 'bottle', 'color': 'red',
                                                          'attributes': []}
    assert t['destination']['type'] == 'placement_area' and t['action'] == 'pick_and_place'
    validate(t)


def test_hallucinated_colour_removed():
    t, issues = postprocess(llm('bottle', 'red', 'table'), 'move the bottle to the table')
    assert t['target_object']['color'] is None and any('colour' in i for i in issues)


def test_hallucinated_destination_replaced_by_users_words():
    t, _ = postprocess(llm('box', 'blue', 'placement area'),
                       'grab the blue box and place it on the purple tray')
    assert t['destination']['type'] == 'purple tray'


def test_unknown_object_kept_from_text():
    t, _ = postprocess(llm(action='unknown', status='ambiguous'),
                       'Pick the yellow cup and drop it in the drop zone')
    assert t['target_object']['type'] == 'cup' and t['target_object']['color'] == 'yellow'
    assert t['destination']['type'] == 'placement_area'


def test_missing_destination_asks_where():
    for text in ('pick up the red bottle and put it somewhere', 'pick up the red bottle'):
        t, _ = postprocess(llm('bottle', 'red', None), text)
        assert t['status'] == 'ambiguous'
        assert t['clarification'] == 'Where should I place the red bottle?'


def test_colour_only_asks_for_type():
    t, _ = postprocess(llm('cylinder', 'red', 'table'), 'move the red one to the table')
    assert t['status'] == 'ambiguous' and 'bottle, box or cylinder' in t['clarification']


def test_non_task_is_invalid():
    t, _ = postprocess(llm(action='unknown', status='ambiguous'), "what's the weather like?")
    assert t['status'] == 'invalid'


def test_schema_rejects_bad_llm_output():
    import jsonschema
    with pytest.raises(jsonschema.ValidationError):
        postprocess({'action': 'fly'}, 'fly away')


def test_rule_extract():
    o, d = rule_extract('Could you take the green box to the shelf please')
    assert o == {'type': 'box', 'color': 'green', 'attributes': []} and d == 'shelf'


# ---------------------------------------------------------------- tracker
def vis_all(_):
    return 'visible'


def test_tracker_accumulates_and_separates_colours():
    tr = Tracker(0.15, 20, 3.0)
    for k in range(6):
        tr.update(k * 0.25, [{'key': 'red', 'position': [1.0, 0.0, 0.5], 'type': 'bottle'},
                             {'key': 'blue', 'position': [1.05, 0.0, 0.5], 'type': 'bottle'}],
                  vis_all)
    assert len(tr.tracks) == 2 and all(t.n_obs == 6 for t in tr.tracks.values())


def test_tracker_removes_object_absent_while_in_view():
    tr = Tracker(0.15, 20, 3.0)
    tr.update(0.0, [{'key': 'red', 'position': [1, 0, 0.5]}], vis_all)
    tr.update(1.0, [], vis_all)
    assert len(tr.tracks) == 1
    tr.update(4.1, [], vis_all)
    assert len(tr.tracks) == 0


def test_tracker_keeps_occluded_or_out_of_view_tracks():
    tr = Tracker(0.15, 20, 3.0)
    tr.update(0.0, [{'key': 'red', 'position': [1, 0, 0.5]}], vis_all)
    for t in (1.0, 5.0, 50.0):
        tr.update(t, [], lambda p: 'occluded')
    assert len(tr.tracks) == 1


def test_tracker_ignores_missing_depth():
    tr = Tracker(0.15, 20, 3.0)
    tr.update(0.0, [{'key': 'red', 'position': None, 'depth_valid': False}], vis_all)
    assert not tr.tracks


# ---------------------------------------------------------------- vision
def test_backproject_project_roundtrip():
    K = np.array([[467.0, 0, 320], [0, 467.0, 240], [0, 0, 1]])
    p = vision.backproject(np.array([400.0]), np.array([100.0]), np.array([2.0]), K)[0]
    uvz = vision.project(np.eye(4), K, p, (480, 640))
    assert uvz == pytest.approx((400.0, 100.0, 2.0))


def test_cylinder_vs_box_profile():
    rng = np.linspace(-np.pi / 2 * 0.9, np.pi / 2 * 0.9, 25)
    u, w = 0.03 * np.sin(rng), -0.03 * np.cos(rng)
    r, cres = vision.circle_fit(u, w)
    assert r == pytest.approx(0.03, abs=0.002) and cres < 1e-4
    ub = np.linspace(-0.04, 0.04, 25)
    wb = np.abs(ub) - 0.04               # box corner seen at 45 deg
    _, cres_b = vision.circle_fit(ub, wb)
    assert vision.two_line_residual(ub, wb) < 1e-6 < cres_b


def test_hsv_red_wraps():
    img = np.zeros((20, 20, 3), np.uint8)
    img[5:15, 5:15] = (204, 13, 13)      # red (0.8, 0.05, 0.05)
    blobs, _ = vision.find_blobs(img, {'red': [0, 6, 120, 50, 174, 180, 120, 50],
                                       'blue': [105, 128, 120, 40]}, 20)
    assert [b.color for b in blobs] == ['red']


# ---------------------------------------------------------------- surfaces (M3 fixes)
SURF_CFG = {'surface_z_range': [0.2, 1.0], 'surface_cell': 0.05, 'surface_min_area': 0.06,
            'surface_z_tol': 0.012, 'surface_min_width': 0.2, 'surface_max_vertical_fraction': 0.4,
            'surface_types': ['placement_area', 'table', 'shelf'],
            'placement_area_hsv': [23, 35, 120, 255], 'table_hsv': [10, 22, 50, 130],
            'shelf_hsv': [0, 180, 0, 40]}


def _plane(x0, x1, y0, y1, z, step=0.02):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def test_surface_types_from_measured_colours():
    pts = np.vstack([_plane(0, 0.6, 0, 0.8, 0.40), _plane(2, 2.5, 0, 0.5, 0.60)])
    hsv = np.vstack([np.tile([27, 164, 200], (len(_plane(0, 0.6, 0, 0.8, 0.40)), 1)),
                     np.tile([19, 191, 200], (len(_plane(2, 2.5, 0, 0.5, 0.60)), 1))])
    out = vision.find_surfaces(pts, hsv, SURF_CFG)
    assert [s.surface_type for s in out] == ['placement_area']     # orange crate top rejected


def test_wall_slice_is_not_a_surface():
    xs = np.arange(0, 2, 0.02)
    zs = np.arange(0.0, 1.0, 0.004)
    X, Z = np.meshgrid(xs, zs)
    wall = np.column_stack([X.ravel(), np.zeros(X.size), Z.ravel()])
    wall = np.vstack([wall + [0, dy, 0] for dy in (0.0, 0.1, 0.2)])     # 0.2 m thick, grey
    out = vision.find_surfaces(wall, np.tile([30, 5, 200], (len(wall), 1)), SURF_CFG)
    assert out == []


def test_tracker_ignores_moving_camera_positions_once_still_ones_exist():
    tr = Tracker(0.15, 20, 3.0)
    tr.update(0.0, [{'key': 'red', 'position': [1.10, 0, 0.5], 'position_reliable': False}], vis_all)
    for k in range(5):
        tr.update(0.2 * (k + 1), [{'key': 'red', 'position': [1.0, 0, 0.5]}], vis_all)
    tr.update(2.0, [{'key': 'red', 'position': [1.08, 0.05, 0.5], 'position_reliable': False}], vis_all)
    t = next(iter(tr.tracks.values()))
    assert t.n_obs == 7 and t.position_std < 1e-9 and t.position[0] == pytest.approx(1.0)


# ---------------------------------------------------------------- destination references
from language_understanding.schema import destination_ref  # noqa: E402


@pytest.mark.parametrize('text,ref', [
    ('Pick up the red bottle and put it on table 2', 'ref:2'),
    ('put the red bottle on the table number two', 'ref:2'),
    ('place it on the second table', 'ref:2'),
    ('put it on the other table', 'ref:other'),
    ('put it on the table on the left', 'ref:left'),
    ('move it to the right table', 'ref:right'),
    ('put it on the table', None),
    ('put it in the placement area', None)])
def test_destination_ref(text, ref):
    assert destination_ref(text) == ref


def test_ref_survives_grounding_and_bare_table_has_none():
    t, _ = postprocess(llm('bottle', 'red', 'table 2'), 'Pick up the red bottle and put it on table 2')
    assert t['destination'] == {'type': 'table', 'attributes': ['ref:2']} and t['status'] == 'ok'
    t, _ = postprocess(llm('bottle', 'red', 'table'), 'Pick up the red bottle and put it on the table')
    assert t['destination'] == {'type': 'table', 'attributes': []}
    t, _ = postprocess(llm('bottle', 'red', None), 'pick up the red bottle and put it on table 2')
    assert t['destination'] == {'type': 'table', 'attributes': ['ref:2']}



def test_resume_after_user_choice_reverifies_from_the_object():
    sm = TaskStateMachine()
    for st in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'VERIFYING_DESTINATION',
               'WAITING_FOR_USER', 'VERIFYING_OBJECT']:
        sm.transition(st)
    with pytest.raises(IllegalTransition):
        sm.transition('NAVIGATING')          # still no motion before TASK_VALID
    assert not sm.motion_allowed


def test_search_question_transitions():
    sm = TaskStateMachine()
    for st in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'WAITING_FOR_USER', 'TASK_INVALID']:
        sm.transition(st)                    # "no" to "Search the room?" -> not present
    sm = TaskStateMachine()
    for st in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'WAITING_FOR_USER', 'CANCELLED']:
        sm.transition(st)                    # "stop" while the question is open
    sm = TaskStateMachine()
    for st in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'WAITING_FOR_USER',
               'VERIFYING_OBJECT', 'VERIFYING_OBJECT', 'VERIFYING_DESTINATION', 'TASK_VALID']:
        sm.transition(st)                    # "yes": search progress, then verified
    sm = TaskStateMachine()
    for st in ['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'WAITING_FOR_USER']:
        sm.transition(st)
    with pytest.raises(IllegalTransition):
        sm.transition('NAVIGATING')          # never straight to task motion from a question


# ---------------------------------------------------------------- M13: go back to the start
from language_understanding.schema import navigation_intent, validate  # noqa: E402


@pytest.mark.parametrize('text', ['Go back to the start', 'go to the origin', 'Please go home',
                                  'return to the starting position', 'go back to where you started',
                                  'drive to the initial position', 'Go back'])
def test_go_home_phrases(text):
    t = navigation_intent(text)
    assert t and t['action'] == 'go_to' and t['destination']['type'] == 'home'
    validate(t)


@pytest.mark.parametrize('text', ['Pick up the red bottle and put it in the placement area',
                                  'move the red bottle to the start', 'go to the table',
                                  'start picking the bottle', 'what is the origin of this'])
def test_not_go_home(text):
    assert navigation_intent(text) is None


def test_go_to_transitions():
    sm = TaskStateMachine()
    for st in ['RECEIVED', 'INTERPRETING', 'VERIFYING_DESTINATION', 'TASK_VALID', 'NAVIGATING', 'COMPLETED']:
        sm.transition(st)


@pytest.mark.parametrize('text', ['go to origin place', 'go back to the exact place', 'reverse to your place',
                                  'go to your place', 'return to the original position'])
def test_go_home_phrases_from_the_user(text):
    assert navigation_intent(text) is not None


from language_understanding.schema import merge_clarification  # noqa: E402


def test_short_replies_complete_the_previous_command():
    p = {'action': 'pick', 'target_object': {'type': None, 'color': 'red', 'attributes': []},
         'destination': None, 'required_manipulation': 'grasp', 'verification_requirements': [],
         'status': 'ambiguous', 'clarification': 'Which red object do you mean?'}
    m = merge_clarification(p, 'red box')
    assert m['target_object'] == {'type': 'box', 'color': 'red', 'attributes': []} and not m['destination']
    m2 = merge_clarification(m, 'placement area')
    assert m2['destination']['type'] == 'placement_area' and m2['action'] == 'pick_and_place'
    t, _ = postprocess(m2, 'red. red box. placement area')
    assert t['status'] == 'ok'
    assert merge_clarification(m, 'table 2')['destination'] == {'type': 'table', 'attributes': ['ref:2']}
    assert merge_clarification(p, 'hello there') is None          # adds nothing: not merged
    assert merge_clarification(m2, 'blue') is None               # never overwrites what was given
