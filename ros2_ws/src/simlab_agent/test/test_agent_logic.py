import json
import math

import numpy as np
from simlab_agent.llm import (answer_schema, build_system_prompt, OllamaClient,
                              OpenAICompatibleClient, parse_answer)
from simlab_agent.places import (approach_pose, distance_to, neighbors, OccupancyMap, Place,
                                 PlaceRules)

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

    def cell(self, x, y):
        return (x, y)

    class _Clearance:

        def __getitem__(self, xy):
            return xy[1] - 0.5                  # distance to the wall

    clearance = _Clearance()


def test_approach_pose_prefers_the_front_and_faces_the_furniture():
    item = {'min': [1.0, 2.0], 'max': [2.0, 3.0], 'front_yaw': 0.0}      # faces +x
    x, y, yaw = approach_pose(item, FakeGrid(), PlaceRules(standoff=0.4, min_clearance=0.3))
    assert math.isclose(x, 2.4) and math.isclose(y, 2.5)
    assert math.isclose(abs(yaw), math.pi)                                # looking back at it


def test_approach_pose_uses_another_side_when_the_front_is_blocked():
    # Its front faces the wall.
    item = {'min': [1.0, 0.6], 'max': [2.0, 1.6], 'front_yaw': -math.pi / 2}
    x, y, yaw = approach_pose(item, FakeGrid(), PlaceRules(standoff=0.4, min_clearance=0.3))
    assert y >= 0.8


def test_distance_to_counts_cells():
    mask = np.zeros((5, 5), dtype=bool)
    mask[0, 0] = True
    d = distance_to(mask)
    assert d[0, 0] == 0 and d[0, 4] == 4 and math.isclose(d[1, 1], math.sqrt(2))


def two_rooms(gap_cells: int) -> OccupancyMap:
    """Two 2 m rooms side by side (10 cm cells), joined by a doorway `gap_cells` wide."""
    grid = OccupancyMap.__new__(OccupancyMap)
    grid.resolution, grid.origin, grid.reachable = 0.1, (0.0, 0.0), None
    occupied = np.zeros((22, 43), dtype=bool)
    occupied[[0, -1], :] = True
    occupied[:, [0, 21, -1]] = True
    mid = 11 - gap_cells // 2
    occupied[mid:mid + gap_cells, 21] = False
    grid.occupied, grid.free = occupied, ~occupied
    grid.clearance = distance_to(occupied) * grid.resolution
    return grid


def test_restrict_to_reachable_blocks_rooms_behind_a_narrow_door():
    grid = two_rooms(gap_cells=4)                       # 0.4 m door
    grid.restrict_to_reachable((1.0, 1.1), path_clearance=0.25)
    assert grid.can_stand(1.0, 1.1, 0.3)                # the start room
    assert not grid.can_stand(3.2, 1.1, 0.3)            # the room behind the door


def test_restrict_to_reachable_lets_the_robot_through_a_wide_door():
    grid = two_rooms(gap_cells=8)                       # 0.8 m door
    grid.restrict_to_reachable((1.0, 1.1), path_clearance=0.25)
    assert grid.can_stand(3.2, 1.1, 0.3)


def test_approach_pose_takes_the_most_open_side_when_the_front_is_blocked():
    # Front faces the wall; of the two free sides, +y (away from the wall) is more open than +-x.
    item = {'min': [1.0, 0.6], 'max': [2.0, 1.0], 'front_yaw': -math.pi / 2}
    x, y, yaw = approach_pose(item, FakeGrid(), PlaceRules(standoff=0.4, min_clearance=0.3))
    assert math.isclose(y, 1.4) and math.isclose(yaw, -math.pi / 2)


def test_neighbors_names_what_stands_close_and_skips_what_sits_on_it():
    def box(name, x0, y0, x1, y1, room='living room'):
        return {'name': name, 'room': room, 'min': [x0, y0], 'max': [x1, y1]}
    stand = box('TV stand', 0.0, 0.0, 1.0, 0.5)
    furniture = [stand,
                 box('TV', 0.2, 0.1, 0.8, 0.4),                  # on the stand: not a neighbor
                 box('Living room plant 1', 1.2, 0.0, 1.5, 0.3),  # 0.2 m away
                 box('Living room plant 2', 1.3, 0.2, 1.6, 0.5),  # same kind: named once
                 box('Sofa', 3.0, 0.0, 4.0, 1.0),                # too far
                 box('Bed', 0.0, 0.6, 1.0, 1.0, room='bedroom')]  # other room
    assert neighbors(stand, furniture) == ['a potted plant']


def test_both_clients_hold_the_model_to_the_place_list():
    ollama = OllamaClient(url='http://unused').body('go to the bed', PLACES)['format']
    openai = OpenAICompatibleClient('m', 'http://unused', 'k').body('go to the bed', PLACES)
    schema = openai['response_format']['json_schema']['schema']
    assert openai['response_format']['type'] == 'json_schema'
    assert schema == ollama
    assert schema['properties']['place']['enum'] == ['fridge', 'bed', 'unknown']
