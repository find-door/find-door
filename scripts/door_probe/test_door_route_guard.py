"""문 평면을 가로지르는 접근만 취소 대상으로 삼는다."""

from door_route_guard import blocked_door_ahead


DOOR = dict(id='door_000001', position=[1., 0., 0.], passage='blocked',
            passage_geometry=dict(normal_xy=[1., 0.], aperture_width_m=1.2))


def test_closed_door_crossing_blocks_planned_goal():
    assert blocked_door_ahead((0., 0.), [(0., 0.), (.6, 0.), (2., 0.)], [DOOR]) == DOOR['id']


def test_route_along_wall_or_outside_door_does_not_block():
    assert blocked_door_ahead((.8, -1.), [(.8, -1.), (.8, 1.)], [DOOR]) is None
    assert blocked_door_ahead((0., .9), [(0., .9), (1.5, .9)], [DOOR]) is None


def test_unknown_and_far_ahead_or_behind_door_do_not_block():
    assert blocked_door_ahead((0., 0.), [(0., 0.), (2., 0.)], [dict(DOOR, passage='unknown')]) is None
    assert blocked_door_ahead((0., 0.), [(0., 0.), (2., 0.)], [DOOR], lookahead=.8) is None
    assert blocked_door_ahead((1.3, 0.), [(0., 0.), (1.3, 0.), (2., 0.)], [DOOR]) is None
