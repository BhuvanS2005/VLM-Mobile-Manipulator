"""Unit tests for task consistency verification (synthetic tracks are allowed only here)."""
import copy
import os
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'task_verification'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'navigation'))
from task_verification.verifier import (DEFAULT_CFG, MSG_DEST_MISSING, verify,  # noqa: E402
                                        verify_destination, verify_object)

NOW = 1000.0


def obj(id_, color, otype, x=1.0, y=0.0, n=10, age=0.5, std=0.005, tconf=1.0, cconf=0.8,
        depth=True):
    return {'id': id_, 'color': color, 'object_type': otype, 'x': x, 'y': y, 'z': 0.5,
            'n_observations': n, 'last_seen': NOW - age, 'first_seen': NOW - 60,
            'position_std': std, 'type_confidence': tconf, 'color_confidence': cconf,
            'confidence': tconf * cconf, 'depth_valid': depth, 'in_view': True}


def surf(id_, stype='placement_area', z=0.40, n=10, age=1.0, area=0.4, free_r=0.15):
    return {'id': id_, 'surface_type': stype, 'x': 5.0, 'y': 0.0, 'z': z, 'area': area,
            'free_fraction': 1.0, 'free_spot': [5.0, 0.0, z], 'free_spot_radius': free_r,
            'n_observations': n, 'last_seen': NOW - age, 'in_view': False}


def task(color='red', otype='bottle', dest='placement_area'):
    return {'action': 'pick_and_place',
            'target_object': {'type': otype, 'color': color, 'attributes': []},
            'destination': {'type': dest, 'attributes': []} if dest else None,
            'required_manipulation': 'grasp_and_place', 'verification_requirements': [],
            'status': 'ok', 'clarification': None}


SCENE = [obj('red_1', 'red', 'bottle', 2.7), obj('blue_2', 'blue', 'bottle', 3.0),
         obj('green_3', 'green', 'bottle', 3.3)]


# ---------------------------------------------------------------- object
def test_found_selects_only_the_requested_colour():
    r = verify_object(task(), SCENE, NOW)
    assert r.status == 'FOUND' and r.id == 'red_1' and r.state == 'TASK_VALID'


def test_missing_object_exact_message_and_no_substitution():
    scene = [o for o in SCENE if o['color'] != 'red']
    r = verify_object(task(), scene, NOW)
    assert r.status == 'NOT_FOUND' and r.id == '' and r.state == 'TASK_INVALID'
    assert r.message == ('The red bottle is not present in the environment. '
                         'Please check the environment and try again.')


def test_missing_message_uses_requested_name():
    r = verify_object(task('green', 'box'), SCENE, NOW)
    assert r.message.startswith('The green box is not present in the environment.')


def test_same_colour_other_type_is_not_substituted():
    scene = [obj('red_box', 'red', 'box')]
    assert verify_object(task(), scene, NOW).status == 'NOT_FOUND'


def test_two_matching_objects_are_ambiguous():
    scene = SCENE + [obj('red_9', 'red', 'bottle', 4.0)]
    r = verify_object(task(), scene, NOW)
    assert r.status == 'AMBIGUOUS' and r.state == 'WAITING_FOR_USER' and r.id == ''
    assert 'red_1' in r.candidates and 'red_9' in r.candidates


def test_unspecified_colour_with_several_bottles_is_ambiguous():
    r = verify_object(task(color=None), SCENE, NOW)
    assert r.status == 'AMBIGUOUS' and len(r.candidates) == 3


def test_unspecified_colour_single_match_found():
    r = verify_object(task(color=None, otype='bottle'), [SCENE[1]], NOW)
    assert r.status == 'FOUND' and r.id == 'blue_2'


def test_uncertain_type_same_colour_blocks_identity():
    scene = [obj('red_1', 'red', 'bottle'), obj('red_u', 'red', 'unknown', 4.0, tconf=0.4)]
    r = verify_object(task(), scene, NOW)
    assert r.status == 'AMBIGUOUS'


def test_only_uncertain_candidate_asks_user():
    scene = [obj('red_u', 'red', 'cylinder', tconf=0.5)]
    r = verify_object(task(), scene, NOW)
    assert r.status == 'UNCERTAIN' and r.state == 'WAITING_FOR_USER'


@pytest.mark.parametrize('kw,reason', [
    ({'n': 2}, 'observations'), ({'std': 0.2}, 'inconsistent'), ({'tconf': 0.5}, 'type'),
    ({'cconf': 0.3}, 'colour'), ({'depth': False}, 'depth')])
def test_weak_evidence_is_uncertain(kw, reason):
    r = verify_object(task(), [obj('red_1', 'red', 'bottle', **kw)], NOW)
    assert r.status == 'UNCERTAIN' and any(reason in x for x in r.reasons)


def test_stale_observation_is_not_trusted():
    r = verify_object(task(), [obj('red_1', 'red', 'bottle', age=500)], NOW)
    assert r.status == 'STALE' and r.state == 'WAITING_FOR_USER' and r.id == ''


def test_thresholds_are_configurable():
    cfg = copy.deepcopy(DEFAULT_CFG)
    cfg['object']['min_observations'] = 50
    assert verify_object(task(), SCENE, NOW, cfg).status == 'UNCERTAIN'


def test_stale_duplicate_does_not_cause_ambiguity():
    scene = [obj('red_1', 'red', 'bottle'), obj('red_old', 'red', 'bottle', 4.0, age=500)]
    assert verify_object(task(), scene, NOW).status == 'FOUND'


# ---------------------------------------------------------------- destination
def test_destination_found():
    r = verify_destination(task(), [surf('pa_1')], NOW)
    assert r.status == 'FOUND' and r.id == 'pa_1'


def test_missing_destination_exact_message():
    r = verify_destination(task(), [surf('t_1', 'table')], NOW)
    assert r.status == 'NOT_FOUND' and r.state == 'TASK_INVALID'
    assert r.message == MSG_DEST_MISSING == ('The requested destination is not present in the '
                                             'environment. Please check the environment and try again.')


def test_unknown_destination_type_is_missing():
    r = verify_destination(task(dest='purple tray'), [surf('pa_1')], NOW)
    assert r.status == 'NOT_FOUND' and r.message == MSG_DEST_MISSING


def test_destination_without_free_space_is_unsuitable():
    r = verify_destination(task(), [surf('pa_1', free_r=0.02)], NOW)
    assert r.status == 'UNSUITABLE' and r.state == 'TASK_INVALID'


def test_destination_out_of_reach_is_unsuitable():
    r = verify_destination(task(), [surf('pa_1', z=1.5)], NOW)
    assert r.status == 'UNSUITABLE'


def test_two_tables_ambiguous():
    r = verify_destination(task(dest='table'), [surf('t1', 'table'), surf('t2', 'table')], NOW)
    assert r.status == 'AMBIGUOUS' and r.state == 'WAITING_FOR_USER'


def test_stale_destination():
    r = verify_destination(task(), [surf('pa_1', age=5000)], NOW)
    assert r.status == 'STALE'


def test_no_destination_needed_for_pick():
    t = task(dest=None)
    t['action'] = 'pick'
    assert verify_destination(t, [], NOW).status == 'NOT_REQUIRED'


# ---------------------------------------------------------------- combined
def test_object_checked_before_destination():
    scene = [o for o in SCENE if o['color'] != 'red']
    o, d, s = verify(task(), scene, [], NOW)
    assert o.status == 'NOT_FOUND' and d.status == 'NOT_REQUIRED' and s is o


def test_valid_task():
    o, d, s = verify(task(), SCENE, [surf('pa_1')], NOW)
    assert s.status == 'FOUND' and o.id == 'red_1' and d.id == 'pa_1' and s.state == 'TASK_VALID'


def test_valid_object_missing_destination():
    o, d, s = verify(task(), SCENE, [], NOW)
    assert o.ok and d.status == 'NOT_FOUND' and s.message == MSG_DEST_MISSING



# ---------------------------------------------------------------- which table (M9)
def table(id_, x, y, n=10):
    return {'id': id_, 'surface_type': 'table', 'x': x, 'y': y, 'z': 0.40, 'sx': 1.2, 'sy': 0.6,
            'area': 0.6, 'free_fraction': 1.0, 'free_spot': [x, y, 0.4], 'free_spot_radius': 0.2,
            'n_observations': n, 'last_seen': NOW - 1.0, 'in_view': False}


TABLES = [table('surface_table_5', 3.6, 2.4), table('surface_table_2', 3.0, -2.6)]
BOTTLE = {'object_xy': (2.8, -2.45), 'objects': []}


def ttask(*attrs):
    t = task(dest='table')
    t['destination']['attributes'] = list(attrs)
    return t


def test_bare_table_with_two_asks_with_numbered_choices():
    r = verify_destination(ttask(), TABLES, NOW, context=BOTTLE)
    assert r.status == 'AMBIGUOUS' and r.state == 'WAITING_FOR_USER' and r.id == ''
    assert [c['label'] for c in r.choices] == ['table 1', 'table 2']        # south to north
    assert [c['id'] for c in r.choices] == ['surface_table_2', 'surface_table_5']


def test_table_number():
    r = verify_destination(ttask('ref:2'), TABLES, NOW, context=BOTTLE)
    assert r.status == 'FOUND' and r.id == 'surface_table_5' and 'table 2' in r.message
    r = verify_destination(ttask('ref:3'), TABLES, NOW, context=BOTTLE)
    assert r.status == 'NOT_FOUND' and r.message == MSG_DEST_MISSING


def test_other_table_is_not_the_one_the_object_stands_on():
    r = verify_destination(ttask('ref:other'), TABLES, NOW, context=BOTTLE)
    assert r.status == 'FOUND' and r.id == 'surface_table_5' and 'stands on table 1' in r.message


def test_other_table_without_object_on_a_table_asks():
    r = verify_destination(ttask('ref:other'), TABLES, NOW, context={'object_xy': (0.0, 0.0)})
    assert r.status == 'AMBIGUOUS' and len(r.choices) == 2


def test_left_right_from_the_robot_pose():
    ctx = {'robot_pose': (3.2, -0.2, 0.0), 'objects': []}     # facing +x: north is on the left
    assert verify_destination(ttask('ref:left'), TABLES, NOW, context=ctx).id == 'surface_table_5'
    assert verify_destination(ttask('ref:right'), TABLES, NOW, context=ctx).id == 'surface_table_2'


def test_user_choice_by_id():
    r = verify_destination(ttask('id:surface_table_5'), TABLES, NOW, context=BOTTLE)
    assert r.status == 'FOUND' and r.id == 'surface_table_5' and 'chosen by the user' in r.message
    r = verify_destination(ttask('id:surface_gone'), TABLES, NOW, context=BOTTLE)
    assert r.status == 'NOT_FOUND'


def test_full_table_is_unsuitable_no_free_space():
    crowd = [{'id': f'o{i}', 'x': x, 'y': y, 'z': 0.52} for i, (x, y) in enumerate(
        [(x, y) for x in [3.0 + 0.1 * k for k in range(13)] for y in (2.15, 2.25, 2.35, 2.45, 2.55, 2.65)])]
    r = verify_destination(ttask('ref:2'), TABLES, NOW, context={'objects': crowd, 'object_xy': None})
    assert r.status == 'UNSUITABLE' and 'no free space' in r.message


def test_briefly_seen_table_does_not_shift_the_numbers():
    ghost = table('surface_table_3', 2.5, -3.2, n=1)          # partial view, 1 observation
    r = verify_destination(ttask('ref:2'), TABLES + [ghost], NOW, context=BOTTLE)
    assert r.status == 'FOUND' and r.id == 'surface_table_5' and '(3.60, 2.40)' in r.message


def test_bare_table_asks_even_if_the_second_table_is_only_partly_seen():
    partly = table('surface_table_3', 3.6, 2.4, n=2)                 # seen, but < 3 observations
    r = verify_destination(ttask(), [table('surface_table_1', 3.0, -2.6), partly], NOW, context=BOTTLE)
    assert r.status == 'AMBIGUOUS' and r.state == 'WAITING_FOR_USER' and r.id == ''
    assert [c['label'] for c in r.choices] == ['table 1', 'table (partly seen)']
    assert 'partly seen' in r.message
    # choosing the partly seen one is still verified: not confirmed -> no motion, user informed
    r2 = verify_destination(ttask('id:surface_table_3'), [table('surface_table_1', 3.0, -2.6), partly],
                            NOW, context=BOTTLE)
    assert r2.status == 'UNCERTAIN' and r2.id == ''
    # one table seen in total: no question
    assert verify_destination(ttask(), [table('surface_table_1', 3.0, -2.6)], NOW,
                              context=BOTTLE).status == 'FOUND'


# ---------------------------------------------------------------- M13: survey memory
def test_remembered_object_is_accepted_for_navigation_but_never_for_grasping():
    seen_long_ago = [obj('red_1', 'red', 'bottle', age=500)]
    r = verify_object(task(), seen_long_ago, NOW, allow_memory=True)
    assert r.status == 'FOUND' and r.id == 'red_1' and 'I last saw the red bottle 500 seconds ago' in r.message
    assert verify_object(task(), seen_long_ago, NOW).status == 'STALE'            # fresh check (grasp)
    o, d, s = verify(task(), seen_long_ago, [surf('pa_1')], NOW, scope='object_fresh')
    assert o.status == 'STALE' and not s.ok
    o, d, s = verify(task(), seen_long_ago, [surf('pa_1')], NOW)                  # task verification
    assert s.ok and o.id == 'red_1'


def test_memory_limits():
    assert verify_object(task(), [obj('red_1', 'red', 'bottle', age=5000)], NOW,
                         allow_memory=True).status == 'STALE'                    # older than 30 min
    weak = [obj('red_1', 'red', 'bottle', age=500, n=2)]                          # stale AND too few views
    assert verify_object(task(), weak, NOW, allow_memory=True).status == 'STALE'     # not accepted
    two = [obj('red_1', 'red', 'bottle', age=500), obj('red_2', 'red', 'bottle', 4.0, age=600)]
    assert verify_object(task(), two, NOW, allow_memory=True).status == 'STALE'  # never pick one silently
