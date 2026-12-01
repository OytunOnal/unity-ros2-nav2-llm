import json
import math

import numpy as np
from simlab_agent.llm import answer_schema, build_system_prompt, parse_answer
from simlab_agent.places import approach_pose, distance_to, Place

PLACES = [Place('fridge', 'the fridge', 'kitchen', 1.0, 2.0, 0.0),
          Place('bed', 'the bed', 'bedroom', 3.0, 1.0, 1.57)]
IDS = [p.id for p in PLACES]


def test_prompt_lists_every_place():
    prompt = build_system_prompt(PLACES)
    assert '- fridge: the fridge (kitchen)' in prompt
    assert '- bed: the bed (bedroom)' in prompt


def test_schema_only_allows_known_places_or_unknown():
    enum = answer_schema(IDS)['properties']['place']['enum']
    assert enum == ['fridge', 'bed', 'unknown']


def test_parse_answer_accepts_a_known_place():
    assert parse_answer(json.dumps({'place': 'bed', 'reason': 'sleep'}), IDS) == ('bed', 'sleep')


def test_parse_answer_rejects_invented_places_and_bad_json():
    assert parse_answer(json.dumps({'place': 'garage', 'reason': ''}), IDS)[0] == 'unknown'
    assert parse_answer('not json', IDS)[0] == 'unknown'


class FakeGrid:
    """Everything free with plenty of clearance, except one wall at y < 0.5."""

    resolution = 0.05

    def can_stand(self, x, y, min_clearance):
        return y >= 0.5 + min_clearance


def test_approach_pose_prefers_the_front_and_faces_the_furniture():
    item = {'min': [1.0, 2.0], 'max': [2.0, 3.0], 'front_yaw': 0.0}      # faces +x
    x, y, yaw = approach_pose(item, FakeGrid(), standoff=0.4, min_clearance=0.3)
    assert math.isclose(x, 2.4) and math.isclose(y, 2.5)
    assert math.isclose(abs(yaw), math.pi)                                # looking back at it


def test_approach_pose_uses_another_side_when_the_front_is_blocked():
    # Its front faces the wall.
    item = {'min': [1.0, 0.6], 'max': [2.0, 1.6], 'front_yaw': -math.pi / 2}
    x, y, yaw = approach_pose(item, FakeGrid(), standoff=0.4, min_clearance=0.3)
    assert y >= 0.8


def test_distance_to_counts_cells():
    mask = np.zeros((5, 5), dtype=bool)
    mask[0, 0] = True
    d = distance_to(mask)
    assert d[0, 0] == 0 and d[0, 4] == 4 and math.isclose(d[1, 1], math.sqrt(2))
