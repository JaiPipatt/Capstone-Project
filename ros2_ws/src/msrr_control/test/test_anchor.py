import math

from msrr_control.navigation import Grid, neighbours, route_to
from msrr_control.topology import coordinates_from_frame, fit_anchor

W = 0.107
SLOTS = [(0.0, 0.0, 0.0), (0.0, W, math.pi / 2), (W, 0.0, 0.0)]


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def test_single_module_gives_its_own_pose():
    pose = (0.3, -0.2, 0.7)
    assert close(fit_anchor([SLOTS[0]], [pose]), pose)


def test_recovers_moved_structure():
    anchor = (0.05, -0.04, math.radians(20))
    world = [coordinates_from_frame(anchor, s) for s in SLOTS]
    assert close(fit_anchor(SLOTS, world), anchor)


def test_noise_is_averaged():
    anchor = (0.1, 0.2, -0.4)
    world = [coordinates_from_frame(anchor, s) for s in SLOTS[:2]]
    world[0] = (world[0][0] + 0.002, world[0][1], world[0][2] + 0.02)
    world[1] = (world[1][0] - 0.002, world[1][1], world[1][2] - 0.02)
    fit = fit_anchor(SLOTS[:2], world, W / 2)
    assert math.hypot(fit[0] - anchor[0], fit[1] - anchor[1]) < 0.003
    assert abs(fit[2] - anchor[2]) < 0.03


def test_route_to_avoids_then_falls_back():
    grid = Grid((0.0, 0.0, 0.0), W, 1)                 # 3x3
    start, goal = (-W, -W, 0.0), (W, W, 0.0)
    route = route_to(grid, start, goal, {(0, 0)}, {(1, -1)})
    nodes = [grid.to_node(p) for p in route[1:-1]]
    assert (0, 0) not in nodes and (1, -1) not in nodes
    # both sides unusable except through an avoided node -> falls back
    route = route_to(grid, start, goal, {(0, 0)}, {(1, -1), (-1, 1)})
    assert route is not None and route[0] == start[:2] and route[-1] == goal[:2]
    assert route_to(grid, start, goal, {(0, 0), (1, -1), (-1, 1)}) is None


def test_route_keeps_clear_of_assembled_slots_when_it_can():
    grid = Grid((0.0, 0.0, 0.0), W, 3)
    filled = {(0, 0)}
    route = route_to(grid, (0.0, -2 * W, 0.0), (2 * W, 0.0, 0.0), filled,
                     neighbours(filled))
    nodes = [grid.to_node(p) for p in route[1:-1]]
    assert not set(nodes) & (neighbours(filled) | filled)
