"""Exercise private AMCL TF routing, acquisition-time registration and raw fallback."""
import math
from types import SimpleNamespace

import pytest

import fake_ros


@pytest.fixture
def node(monkeypatch):
    if not fake_ros.install():
        pytest.skip("this test injects ROS transport and acquisition times")
    from amr_learned_planner.survey_localization_node import SurveyLocalizationNode
    monkeypatch.setattr(SurveyLocalizationNode, "get_namespace", lambda self: "/amr1", raising=False)
    monkeypatch.setattr(fake_ros.Clock, "time", 2.0)
    return SurveyLocalizationNode()


def stamp(seconds):
    ns = round(seconds * 1e9)
    return SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)


def tr(seconds=3.0, source="map", target="amr1/odom_filtered", x=2.0, yaw=0.0):
    q = fake_ros.Quaternion()
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
    p = fake_ros.Vector3()
    p.x = x
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp(seconds), frame_id=source),
                           child_frame_id=target, transform=SimpleNamespace(translation=p, rotation=q))


def envelope(*transforms):
    return SimpleNamespace(transforms=transforms)


def scan(node, t):
    msg = fake_ros.LaserScan()
    msg.header.stamp = stamp(t)
    msg.header.frame_id = "amr1/base_footprint/lidar_sensor"
    msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max = [5.0] * 701, -2.0, .01, .1, 20.
    node.receive_scan(msg)


def odom(node, t, x):
    msg = fake_ros.Odometry()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp(t), node.local_frame, node.base_frame
    msg.pose.pose.position.x = x
    node.receive_odom(msg)


def assert_raw(node, raw, expires):
    output = node.public.messages[-1].transforms[0]
    assert output.header.stamp == stamp(expires)
    assert output.header.frame_id == raw.header.frame_id and output.child_frame_id == raw.child_frame_id
    assert output.transform.translation.x == raw.transform.translation.x
    assert output.transform.rotation.w == raw.transform.rotation.w


def test_private_graph_never_returns_own_correction_to_amcl(node):
    ours, theirs, ekf = tr(), tr(target="amr2/odom_filtered"), tr(source=node.local_frame, target=node.base_frame)
    node.forward_to_amcl(envelope(ours, theirs, ekf))
    assert node.private.messages[-1].transforms == [theirs, ekf]
    node.forward_to_amcl(envelope(ours))
    assert len(node.private.messages) == 1
    node.receive_prior(envelope(theirs, ekf))
    assert not node.public.messages
    node.receive_prior(envelope(ours))
    assert_raw(node, ours, 2.2)
    assert ours.header.stamp == stamp(3.0)
    assert set(node.subscriptions) == {"/tf", "amcl_prior_tf", "odometry/filtered", "lidar"}


def test_corrects_full_scan_at_interpolated_odometry_and_caps_public_validity(node, monkeypatch):
    from amr_learned_planner import survey_localization_node as localization
    calls = []
    def fit(ranges, angle_min, increment, low, high, pose):
        calls.append((ranges, pose))
        return pose[0]+.25, pose[1]-.1, pose[2]
    monkeypatch.setattr(localization, "register_scan", fit)
    odom(node, 1.95, 1.)
    scan(node, 2.0)
    odom(node, 2.05, 1.1)
    raw = tr(yaw=math.pi / 2)
    node.receive_prior(envelope(raw))
    assert len(calls[0][0]) == 701
    assert calls[0][1] == pytest.approx((2., 1.05, math.pi / 2))
    out = node.public.messages[-1].transforms[0]
    assert out.header.stamp == stamp(2.2) and raw.header.stamp == stamp(3.)
    assert out.header.frame_id == raw.header.frame_id and out.child_frame_id == raw.child_frame_id
    assert (out.transform.translation.x, out.transform.translation.y) == pytest.approx((2.25, -.1))
    assert raw.transform.translation.x == 2.
    fake_ros.Clock.time = 2.2
    node.receive_prior(envelope(tr(3.2)))
    assert len(calls) == 1
    assert len(node.public.messages) == 1
    assert node.public.messages[-1].transforms[0].header.stamp == stamp(2.2)
    # The older fit cannot be extended. A delayed current scan and bracketing
    # EKF samples may still supply a fresh measurement for the pending prior.
    odom(node, 2.16, 1.15)
    scan(node, 2.2)
    fake_ros.Clock.time = 2.23
    odom(node, 2.22, 1.22)
    assert node.public.messages[-1].transforms[0].header.stamp == stamp(2.4)
    assert node.public.messages[-1].transforms[0].transform.translation.x == pytest.approx(2.25)
    fake_ros.Clock.time = 2.5
    raw = tr(3.5)
    node.receive_prior(envelope(raw))
    assert_raw(node, raw, 2.7)
    node.receive_prior(envelope(tr(3.1), tr(10.0)))
    assert len(node.public.messages) == 3


def test_rejected_registration_and_clock_reset_restore_raw(node, monkeypatch):
    from amr_learned_planner import survey_localization_node as localization
    monkeypatch.setattr(localization, "register_scan", lambda *a: None)
    node.fit = (1.9, (10., 20., 0.))
    odom(node, 2., 1.)
    scan(node, 2.)
    raw = tr()
    node.receive_prior(envelope(raw))
    assert node.fit is None
    assert_raw(node, raw, 2.2)
    bad = tr(3.02)
    bad.transform.rotation.w = float("nan")
    node.receive_prior(envelope(bad))
    assert len(node.public.messages) == 1
    fake_ros.Clock.time = .2
    raw = tr(1.2)
    node.receive_prior(envelope(raw))
    assert_raw(node, raw, .4)
    assert not node.odom and not node.scans and len(node.priors) == 1


def test_odometry_requires_bracketing_and_handles_yaw_wrap(node):
    from amr_learned_planner.survey_localization_node import odom_at
    data = [(1.0, (0., 0., 3.1)), (1.1, (1., 2., -3.1))]
    assert odom_at(data, 1.05) == pytest.approx((.5, 1., math.pi))
    with_distance = [(t, (*pose, distance)) for (t, pose), distance in zip(data, (2., 4.))]
    assert odom_at(with_distance, 1.05) == pytest.approx((.5, 1., math.pi, 3.))
    assert odom_at(data, .99) is None and odom_at(data, 1.11) is None
    assert odom_at([data[0], (1.7, data[-1][1])], 1.05) is None


def test_delayed_source_cannot_cover_future_query(node):
    fake_ros.Clock.time = 2.21
    node.receive_prior(envelope(tr(3.0)))
    assert not node.public.messages
    fake_ros.Clock.time = 2.23
    # Arrived late enough to leave 20 ms of the source's original public horizon.
    raw = tr(3.05)
    node.receive_prior(envelope(raw))
    assert_raw(node, raw, 2.25)


def test_short_original_tolerance_is_not_extended(node, monkeypatch):
    from amr_learned_planner.survey_localization_node import SurveyLocalizationNode
    monkeypatch.setattr(fake_ros.Node, "parameter_overrides", {"amcl_transform_tolerance": .08})
    relay = SurveyLocalizationNode()
    raw = tr(2.08)
    relay.receive_prior(envelope(raw))
    assert_raw(relay, raw, 2.08)


def test_older_accepted_fix_has_its_own_expiry(node):
    node.fit = (1.91, (9., 7., 0.))
    node.receive_prior(envelope(tr()))
    output = node.public.messages[-1].transforms[0]
    assert output.transform.translation.x == 9.
    assert output.header.stamp == stamp(2.11)
    fake_ros.Clock.time = 2.15
    raw = tr(3.1)
    node.receive_prior(envelope(raw))
    assert_raw(node, raw, 2.3)


def test_reacquisition_uses_original_prior_first_and_requires_a_new_accepted_scan(node, monkeypatch):
    from amr_learned_planner import survey_localization_node as localization
    calls = []
    def fit(*args):
        x, y, yaw = args[-1]
        calls.append(x)
        if math.isclose(fake_ros.Clock.time, 2.1) or x > 10.:
            return None
        return x + .1, y, yaw
    monkeypatch.setattr(localization, "register_scan", fit)
    def step(t, x):
        fake_ros.Clock.time = t
        odom(node, t, 1.)
        scan(node, t)
        raw = tr(t + 1., x=x)
        node.receive_prior(envelope(raw))
        return raw
    step(2., 2.)
    assert calls == [3.]
    original = node.seed
    raw = step(2.1, 15.)
    assert calls[-2:] == pytest.approx([16., 3.1])
    assert node.fit is None and node.seed is original
    assert_raw(node, raw, 2.3)
    step(2.2, 15.)
    assert calls[-2:] == pytest.approx([16., 3.1])
    assert node.seed.stamp == pytest.approx(2.2)
    assert node.public.messages[-1].transforms[0].transform.translation.x == pytest.approx(2.2)
    step(2.3, 4.)
    assert calls[-1] == 5. and len(calls) == 6
    fake_ros.Clock.time = 2.6
    raw = tr(3.6, x=15.)
    node.receive_prior(envelope(raw))
    assert_raw(node, raw, 2.8)
    assert len(calls) == 6


@pytest.mark.parametrize("change", ["gap", "position_jump", "yaw_jump", "older_stamp", "clock_reset"])
def test_odometry_discontinuities_discard_survey_seed(node, change):
    from amr_learned_planner.survey_localization_node import SurveySeed
    odom(node, 2., 0.)
    node.seed = SurveySeed(2., 0., (5., 0., 0.))
    node.fit = (2., node.seed.transform)
    if change == "clock_reset":
        fake_ros.Clock.time = 1.
        node.clock_time()
    elif change == "yaw_jump":
        msg = fake_ros.Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp(2.05), node.local_frame, node.base_frame
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(.5), math.cos(.5)
        node.receive_odom(msg)
    else:
        t, x = {"gap": (2.2, 0.), "position_jump": (2.05, 1.), "older_stamp": (1.99, 0.)}[change]
        fake_ros.Clock.time = max(2., t)
        odom(node, t, x)
    assert node.seed is None and node.fit is None


def test_scan_seed_expires_by_acquisition_age_or_accumulated_track_length(node):
    from amr_learned_planner.survey_localization_node import SurveySeed
    seed = SurveySeed(2., 0., (5., 0., 0.))
    assert seed.usable(32., 10.)
    assert not seed.usable(32.001, 0.) and not seed.usable(1.9, 0.)
    # Out and back to the same location still consumes the distance budget.
    for i in range(121):
        t = 2. + i * .1
        fake_ros.Clock.time = t
        odom(node, t, min(i, 120-i) * .1)
    t, pose = node.odom[-1]
    assert pose[0] == pytest.approx(0.) and pose[3] == pytest.approx(12.)
    assert not seed.usable(t, pose[3])


def test_new_scan_must_still_constrain_both_map_axes(node):
    from amr_learned_planner.survey_localization_node import SurveySeed, match_observation
    from test_survey_registration import scan_at
    pose = (52., 22., 0.)
    raw = (50.5, 22., 0.)
    odometry = (0., 0., 0.)
    seed = SurveySeed(1., 0., (52.1, 22., 0.))
    scan = SimpleNamespace(ranges=scan_at(pose), angle_min=-math.pi, angle_increment=math.tau / 720.,
                           range_min=.12, range_max=25.)
    assert match_observation(scan, 20., odometry, 9., raw, None) is None
    assert match_observation(scan, 20., odometry, 9., raw, seed).transform == pytest.approx(pose, abs=.001)
    assert match_observation(scan, 32., odometry, 9., raw, seed) is None
    assert match_observation(scan, 20., odometry, 10.001, raw, seed) is None
    scan.ranges = scan_at(pose, ((1, 24.9, -3., 57., -1),))
    assert match_observation(scan, 20., odometry, 9., raw, seed) is None
