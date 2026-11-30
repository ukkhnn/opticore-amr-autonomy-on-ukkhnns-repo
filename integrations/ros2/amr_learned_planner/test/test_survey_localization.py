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


def test_private_graph_never_returns_own_correction_to_amcl(node):
    ours, theirs, ekf = tr(), tr(target="amr2/odom_filtered"), tr(source=node.local_frame, target=node.base_frame)
    node.forward_to_amcl(envelope(ours, theirs, ekf))
    assert node.private.messages[-1].transforms == [theirs, ekf]
    node.forward_to_amcl(envelope(ours))
    assert len(node.private.messages) == 1
    node.receive_prior(envelope(theirs, ekf))
    assert not node.public.messages
    node.receive_prior(envelope(ours))
    assert node.public.messages[-1].transforms == [ours]
    assert set(node.subscriptions) == {"/tf", "amcl_prior_tf", "odometry/filtered", "lidar"}


def test_corrects_full_scan_at_interpolated_odometry_and_keeps_original_validity(node, monkeypatch):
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
    assert out.header == raw.header and out.child_frame_id == raw.child_frame_id
    assert (out.transform.translation.x, out.transform.translation.y) == pytest.approx((2.25, -.1))
    assert raw.transform.translation.x == 2.
    fake_ros.Clock.time = 2.2
    node.receive_prior(envelope(tr(3.2)))
    assert len(calls) == 1
    assert node.public.messages[-1].transforms[0].transform.translation.x == pytest.approx(2.25)
    fake_ros.Clock.time = 2.5
    raw = tr(3.5)
    node.receive_prior(envelope(raw))
    assert node.public.messages[-1].transforms == [raw]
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
    assert node.fit is None and node.public.messages[-1].transforms == [raw]
    bad = tr(3.02)
    bad.transform.rotation.w = float("nan")
    node.receive_prior(envelope(bad))
    assert len(node.public.messages) == 1
    fake_ros.Clock.time = .2
    raw = tr(1.2)
    node.receive_prior(envelope(raw))
    assert node.public.messages[-1].transforms == [raw]
    assert not node.odom and not node.scans and len(node.priors) == 1


def test_odometry_requires_bracketing_and_handles_yaw_wrap(node):
    from amr_learned_planner.survey_localization_node import odom_at
    data = [(1.0, (0., 0., 3.1)), (1.1, (1., 2., -3.1))]
    assert odom_at(data, 1.05) == pytest.approx((.5, 1., math.pi))
    assert odom_at(data, .99) is None and odom_at(data, 1.11) is None
    assert odom_at([data[0], (1.7, data[-1][1])], 1.05) is None
