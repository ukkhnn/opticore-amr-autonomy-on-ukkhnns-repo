import math
from types import SimpleNamespace

import numpy as np
import pytest

from amr_learned_planner.core.route_guidance import RouteGuidance
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


class Encounter:
    """One real-time point stream in an arbitrary aisle frame."""

    def __init__(self, heading=0., side=1.):
        self.guide = RouteGuidance()
        c, s = math.cos(heading), math.sin(heading)
        self.world = np.array([[c, -s], [s, c]])
        self.side = side
        self.robot = RobotState(*(self.world @ [4., side * .7]), heading)
        self.original = [tuple(self.world @ [x, 0.]) for x in (0., 5., 8., 20.)]
        self.goal = self.original[-1]
        self.detour = [tuple(self.world @ xy) for xy in ((4., side * .7), (4., 12.), (-3., 12.), (20., 12.), (20., 0.))]
        self.points = np.empty((0, 2))
        angles = np.linspace(-math.pi, math.pi, 720)
        self.coverage = angles, np.ones(720, bool), np.array([.25, 0.]), np.full(720, 8.)
        self.guide.oncoming.track_id = 2
        self.guide.oncoming.aisle = SimpleNamespace(axis=self.world[:, 0])
        self.guide.oncoming.observe = lambda *_: None
        self.revision = 2

    def choose(self, t, along=None, *, key=None, ident=2, live=None, lag=0., velocity=-1.2):
        tracker = self.guide.oncoming.tracker
        tracker.tracks.clear()
        if along is not None:
            x, y = self.world @ [4. + along, -self.side * .35]
            vx, vy = self.world @ [velocity, 0.]
            tracker.tracks.append(SimpleNamespace(track_id=ident, x=x, y=y, vx=vx, vy=vy, radius=.2, last_seen=t))
        return self.guide.select_corridor(t + lag, self.robot, self.detour if live is None else live,
                                          self.original, self.points, self.coverage[:2], scan_stamp=t,
                                          path_revision=self.revision, swept_coverage=self.coverage,
                                          goal_key=self.goal if key is None else key)

    def pass_object(self):
        for t in np.arange(0., 2.5, .25):
            self.choose(t, 1.5 - 1.5 * t)


@pytest.mark.parametrize("heading,side", [(0., 1.), (2.25, -1.)])
def test_passed_track_allows_only_reobserved_finite_previous_route(heading, side):
    e = Encounter(heading, side)
    e.pass_object()
    route = e.choose(2.5)
    assert e.guide.passed_aisle.passed is not None and e.guide.retained
    assert route[-1] == e.goal and route[2:] == e.original[2:]
    assert np.allclose(route[1], e.world @ [6., 0.])
    plan = e.guide.prepare(2.5, e.robot, route, path_state(route, e.robot, .65), e.goal, e.points,
                           coverage=e.coverage, scan_stamp=2.5)
    assert plan.policy_path == route and e.guide.mode == "REJOIN"
    assert e.guide.command(plan, (0., .1))[0] == 0.
    assert e.choose(2.75, live=e.original) == e.original and not e.guide.retained


@pytest.mark.parametrize("invalid", ["closed", "occluded", "missing_beam", "missing_scan", "moving", "reversed"])
def test_certificate_is_withdrawn_before_any_further_forward_command(invalid):
    e = Encounter()
    e.pass_object()
    assert e.guide.retained
    angles, valid, origin, depths = e.coverage
    lag = 0.
    if invalid == "closed":
        e.points = np.array([[.9, -.15]])
    elif invalid == "occluded":
        depths[np.abs(angles) < .55] = .55
    elif invalid == "missing_beam":
        valid[np.abs(angles) < .55] = False
    elif invalid == "missing_scan":
        lag = .51
    elif invalid == "moving":
        # A newly seen track crossing the swept leg reaches it during traversal.
        e.guide.oncoming.tracker.tracks.clear()
        e.guide.oncoming.tracker.tracks.append(SimpleNamespace(track_id=9, x=5., y=-1.5, vx=0., vy=1.,
                                                               radius=.3, last_seen=2.5))
        route = e.guide.select_corridor(2.5, e.robot, e.detour, e.original, e.points, e.coverage[:2],
                                        scan_stamp=2.5, path_revision=2, swept_coverage=e.coverage, goal_key=e.goal)
    elif invalid == "reversed":
        e.revision -= 1
    if invalid != "moving":
        route = e.choose(2.5, lag=lag)
    assert route == e.detour and not e.guide.retained
    assert e.guide.prepare(2.5 + lag, e.robot, route, path_state(route, e.robot, .65), e.goal, e.points,
                           coverage=e.coverage, scan_stamp=2.5) == (0., 0.)


@pytest.mark.parametrize("event", ["lost_before_pass", "different_id", "different_goal", "different_end",
                                   "different_source", "returned", "expired", "outside"])
def test_no_retention_without_a_bounded_same_goal_observed_passage(event):
    e = Encounter()
    if event == "lost_before_pass":
        e.choose(0., 2.)
        e.choose(.4, .6)
        e.choose(.8)
        e.choose(1.2)
        e.choose(1.6, -2.)
        route = e.choose(2., -2.5)
    elif event == "different_id":
        e.choose(0., 2.)
        for t in (.3, .6, .9, 1.2):
            route = e.choose(t, -2., ident=9)
    else:
        e.pass_object()
        if event == "different_goal":
            route = e.choose(2.5, key=(35., 2.))
        elif event == "different_end":
            e.detour[-1] = (20., .3)
            route = e.choose(2.5)
        elif event == "different_source":
            e.original[1] = (5., 1.5)
            route = e.choose(2.5)
        elif event == "returned":
            route = e.choose(2.5, -.5, velocity=.8)
        elif event == "outside":
            e.robot.y = 1.02
            route = e.choose(2.5)
        else:
            for t in np.arange(2.5, 38.5, .5):
                route = e.choose(t)
    assert route == e.detour and not e.guide.retained
