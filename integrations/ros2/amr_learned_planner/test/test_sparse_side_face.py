import numpy as np

from amr_learned_planner.core.route_guidance import RouteGuidance
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


def test_sparse_returns_sliding_on_a_measured_side_face():
    robot = RobotState(0., 0., 0.)
    route = [(0., 0.), (9., 0.)]
    shelf = np.column_stack((np.arange(2.5, 5.8, .20), np.full(17, .85)))

    def patch(x, y):
        return np.array([[x - .13, y + .01], [x, y - .01], [x + .13, y]])

    def after_motion(first, second, cloud, *, path=route, front=4.):
        guide = RouteGuidance()
        state = path_state(path, robot, .65)
        guide.sparse_surface_on_route(0., robot, path, state, first, 4.3, first)
        return guide.sparse_surface_on_route(.1, robot, path, state, second, front, np.vstack((second, cloud)))

    first, next_patch = patch(4.4, .85), patch(4.05, .85)
    assert not after_motion(first, next_patch, shelf)
    # A compact moving object, a break in the observed face, or motion toward
    # the route cannot be explained by different hits on the same long edge.
    assert after_motion(first, next_patch, next_patch)
    assert after_motion(first, next_patch, shelf[shelf[:, 0] <= 4.40])
    assert after_motion(patch(4.4, 1.20), next_patch, shelf)
    assert after_motion(first, next_patch, shelf, front=3.2)
    # The centre can miss a bend while the outside part of the face lies on it.
    assert after_motion(first, next_patch, shelf, path=[(0., 0.), (4.05, 0.), (4.85, .85), (9., 0.)])
    assert after_motion(patch(4.4, .1), patch(4.05, .1), shelf)
