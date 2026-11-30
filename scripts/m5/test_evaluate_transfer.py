"""Regress continuous-pose goal handoff and strict blockage scoring in the Lite probe."""
import math

from evaluate_transfer import TransferEnv, run_trial


def test_goal_handoff_reuses_pose_and_clock_and_counts_warmup():
    env = TransferEnv("sequence")
    obs, _ = env.reset(seed=100)
    while not env.legs:
        previous_clock = env.clock
        obs, _, terminated, truncated, info = env.step([0., 0.])
        assert not terminated and not truncated
    assert info["new_goal"]
    leg = env.legs[0]
    assert leg["goal_error_m"] <= .10
    assert math.dist(env._pose()[:2], leg["arrival_pose_lite"][:2]) < .15
    assert math.dist(env._pose()[:2], env.start) > 3.8
    assert env.clock > previous_clock + .29
    assert env.leg_started < env.elapsed
    assert len(env.io.frames) == 4 and env.last_stamps[0] > previous_clock
    assert len(obs) == 296


def test_blockage_stop_needs_stationary_command_and_continuous_dwell():
    env = TransferEnv("blockage")
    env.reset(seed=100)
    def tick(t, command, velocity):
        env.geometry.set_time(t)
        env._blockage_events({"elapsed": t, "command": command, "velocity": velocity,
                             "pose_lite": (env.start[0] + .1*t, env.start[1], 0.)})

    tick(1., (.2, 0.), (.2, 0.))
    tick(2., (0., 0.), (0., 0.))
    tick(2.35, (0., .001), (0., 0.))
    tick(2.40, (0., 0.), (0., 0.))
    tick(2.75, (0., 0.), (0., 0.))
    assert list(env.events) == ["moving_before_obstacle"]
    tick(2.8, (0., 0.), (0., 0.))
    tick(8., (0., 0.), (0., 0.))
    tick(10., (.2, 0.), (.2, 0.))
    assert "advanced_after_release" not in env.events
    tick(11., (.2, 0.), (.2, 0.))
    assert list(env.events) == ["moving_before_obstacle", "stopped_before_release",
                                "actor_removed", "advanced_after_release"]


def test_forward_only_actor_cannot_pass_return_route():
    class Forward:
        def predict(self, _):
            return (0., 0.)

    result = run_trial(Forward(), "sequence", 100)
    assert not result["passed"]
    assert [leg["outcome"] for leg in result["legs"]][:2] == ["success", "success"]
    assert result["legs"][-1]["outcome"] in ("timeout", "collision")
