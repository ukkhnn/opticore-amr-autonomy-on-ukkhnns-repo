"""Ground-truth time and distance between map cross sections of the recorded forklift approach."""
import csv
import json
import math

import numpy as np

from audit_hybrid_commands import signals
from replay_survey_reacquisition import interpolate, observations
from amr_lite.sensors.lidar import RawLidarSpec, scan_points


SEGMENT_COLUMNS = ["from_x_m", "to_x_m_or_episode_end", "duration_s", "travel_m",
                   "speed_below_0.03_s", "speed_0.03_to_0.30_s", "final_command_below_0.03_s"]


def first_forklift_region_scan(scans, truth, start, end):
    """First scan with three returns in the forklift's map region, without object recognition."""
    mount = RawLidarSpec()
    for t, scan in scans:
        if not start <= t <= end:
            continue
        x, y, yaw = interpolate(truth, t)
        c, s = math.cos(yaw), math.sin(yaw)
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                             min(scan.range_max, 8.), mount_x=mount.mount_x, mount_y=mount.mount_y,
                             mount_yaw=mount.mount_yaw)
        mapped = points @ np.array([[c, s], [-s, c]]) + [x, y]
        inside = (mapped[:, 0] > 5.9) & (mapped[:, 0] < 8.1) & (mapped[:, 1] > 12.9) & (mapped[:, 1] < 17.1)
        if np.count_nonzero(inside) >= 3:
            return round(t - start, 3)
    return None


def first_crossing(values, threshold, times):
    indices = np.flatnonzero((values[:-1] > threshold) & (values[1:] <= threshold))
    if not len(indices):
        return None
    i = indices[0]
    fraction = (values[i] - threshold) / (values[i] - values[i + 1])
    return float(times[i] + fraction * (times[i + 1] - times[i]))


def measure(directory, run):
    with (directory / "episodes.csv").open(newline="") as stream:
        episode, = csv.DictReader(stream)
    report = json.loads((directory.parent / "report.json").read_text())
    trial, = (t for t in report["trials"] if t["run_id"] == run["run_id"])
    if run["id"] != "selection-static" or episode["run_id"] != run["run_id"]:
        raise ValueError(f"unexpected forklift episode in {directory}")
    start, end = float(episode["started"]), float(episode["ended"])
    _, _, truth, scans, _ = observations(directory)
    times = np.array([start] + [t for t, _ in truth if start < t < end] + [end])
    poses = np.array([interpolate(truth, t) for t in times])
    xy = poses[:, :2]
    elapsed = times - start
    steps = np.diff(elapsed)
    distances = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    speed = distances / steps

    data = signals(directory / "bag", trial["bag_sha256"])
    arbiter = data["cmd_arbiter/state"]
    if [a["command"] for a in arbiter] != data["cmd_vel"]:
        raise ValueError(f"final commands differ from arbiter in {directory}")
    ordered = sorted(arbiter, key=lambda a: a["stamp"])
    cmd_times = np.array([a["stamp"] - start for a in ordered])
    cmd_speed = np.array([a["command"][0] for a in ordered])
    # Include the zero command before the first recorded publication when needed.
    cmd_times = np.r_[min(0., cmd_times[0]), cmd_times, max(end - start, cmd_times[-1])]
    cmd_speed = np.r_[0., cmd_speed]

    def overlap(t, begin, finish):
        return np.maximum(0., np.minimum(t[1:], finish) - np.maximum(t[:-1], begin))

    sections = [50, 40, 36, 16, 14, 10, 8, 7, "end"]
    splits = [0., *(first_crossing(xy[:, 0], x, elapsed) for x in sections[1:-1]), elapsed[-1]]
    if any(t is None for t in splits) or np.any(np.diff(splits) <= 0):
        raise ValueError(f"missing ordered approach section in {directory}")
    segments = []
    for a, b, begin, finish in zip(sections, sections[1:], splits, splits[1:]):
        weight = overlap(elapsed, begin, finish)
        stopped_cmd = overlap(cmd_times, begin, finish)[cmd_speed < .03].sum()
        metrics = (finish - begin, speed @ weight, weight[speed < .03].sum(),
                   weight[(speed >= .03) & (speed < .30)].sum(), stopped_cmd)
        segments.append([a, b, *(round(float(v), 3) for v in metrics)])

    detours = [h["stamp"] - start for h in data["learned_planner/health"]
               if start <= h["stamp"] <= end and h["navigation_mode"] == "DETOUR"]
    distance = np.r_[0., np.cumsum(distances)]
    if distance[-1] < 40.:
        raise ValueError(f"physical trajectory shorter than 40 m in {directory}")
    dock_distance = np.linalg.norm(xy - run["goal"], axis=1)
    two_metres = first_crossing(dock_distance, 2., elapsed)
    last_half = overlap(elapsed, elapsed[-1] - .5, elapsed[-1])
    return {"initial_map_x_y_yaw": np.round(poses[0], 4).tolist(),
            "first_8m_scan_with_three_forklift_region_returns_s": first_forklift_region_scan(scans, truth, start, end),
            "first_recorded_detour_s": round(min(detours), 3) if detours else None,
            "40m_physical_travel_s": round(float(np.interp(40., distance, elapsed)), 3),
            "first_within_2m_of_dock_s": round(two_metres, 3) if two_metres is not None else None,
            "remaining_goal_distance_m": round(float(dock_distance[-1]), 4),
            "mean_speed_final_half_second_mps": round(float(speed @ last_half / .5), 4),
            "segments": segments}
