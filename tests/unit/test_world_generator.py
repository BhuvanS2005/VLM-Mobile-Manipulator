"""Unit tests for gazebo_environment.world_generator (layout -> SDF)."""
import copy
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'gazebo_environment'))
from gazebo_environment.world_generator import (LayoutError, generate,  # noqa: E402
                                                load_layout, validate_layout)

LAYOUT = os.path.join(ROOT, 'config', 'world', 'lab_layout.yaml')


@pytest.fixture
def layout():
    return load_layout(LAYOUT)


def _models(sdf):
    world = ET.fromstring(sdf).find('world')
    return {m.get('name'): m for m in world.findall('model')}


def test_project_layout_generates_all_models(layout):
    models = _models(generate(layout))
    expected = {i['name'] for sec in ('walls', 'furniture', 'obstacles', 'objects')
                for i in layout[sec]}
    assert expected <= set(models)
    assert {'wall_north', 'wall_south', 'wall_east', 'wall_west', 'ground_plane'} <= set(models)


def test_objects_are_dynamic_with_mass_and_friction(layout):
    models = _models(generate(layout))
    for o in layout['objects']:
        m = models[o['name']]
        assert m.find('static') is None or m.find('static').text == 'false'
        link = m.find('link')
        assert float(link.find('inertial/mass').text) > 0
        for col in link.findall('collision'):
            assert float(col.find('surface/friction/ode/mu').text) > 0


def test_object_sits_on_its_surface(layout):
    models = _models(generate(layout))
    pose = [float(v) for v in models['red_bottle'].find('pose').text.split()]
    table = next(f for f in layout['furniture'] if f['name'] == 'table_1')
    bottle = next(o for o in layout['objects'] if o['name'] == 'red_bottle')
    assert pose[2] == pytest.approx(0.40 + 0.002)          # default table height + clearance
    assert pose[0] == pytest.approx(table['x'] + bottle['dx'])
    assert pose[1] == pytest.approx(table['y'] + bottle['dy'])


def test_unknown_surface_rejected(layout):
    bad = copy.deepcopy(layout)
    bad['objects'][0]['surface'] = 'no_such_table'
    with pytest.raises(LayoutError, match='unknown surface'):
        generate(bad)


def test_offset_off_surface_rejected(layout):
    bad = copy.deepcopy(layout)
    bad['objects'][0]['dx'] = 2.0
    with pytest.raises(LayoutError, match='off the'):
        generate(bad)


def test_duplicate_names_rejected(layout):
    bad = copy.deepcopy(layout)
    bad['objects'].append(dict(bad['objects'][0]))
    with pytest.raises(LayoutError, match='duplicate'):
        validate_layout(bad)


def test_unknown_colour_rejected(layout):
    bad = copy.deepcopy(layout)
    bad['objects'][0]['color'] = 'purple'
    with pytest.raises(LayoutError, match='unknown colour'):
        generate(bad)


def test_removing_an_object_removes_it_from_world(layout):
    reduced = copy.deepcopy(layout)
    reduced['objects'] = [o for o in reduced['objects'] if o['name'] != 'red_bottle']
    assert 'red_bottle' not in _models(generate(reduced))


@pytest.mark.skipif(shutil.which('gz') is None, reason='gz not installed')
def test_generated_world_passes_gz_sdf_check(layout, tmp_path):
    out = tmp_path / 'world.sdf'
    out.write_text(generate(layout))
    res = subprocess.run(['gz', 'sdf', '-k', str(out)], capture_output=True, text=True)
    assert 'Valid' in res.stdout, res.stdout + res.stderr


def test_yaml_on_key_pitfall_documented():
    # YAML 1.1 parses a bare `on:` key as boolean True; layouts must use `surface:`.
    with open(LAYOUT) as fh:
        raw = yaml.safe_load(fh)
    assert all('surface' in o for o in raw['objects'])
