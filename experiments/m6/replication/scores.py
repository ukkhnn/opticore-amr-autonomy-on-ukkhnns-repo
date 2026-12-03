"""Apply the frozen paired intervals to fixed, unequal numbers of repeats per mission.

The older scorer is part of a registered SHA-256 manifest. Keep it byte-for-byte
reproducible and check equivalence on its published rectangular study in tests.
"""
from collections import Counter

from comparison_scores import MEASURED, paired_metric


def summarize(rows, schedule, mode, policy):
    rows = [r.copy() for r in rows]
    by_key = {(r["mission"], r["arm"], r["repeat"]): r for r in rows}
    if len(rows) != len(by_key) or set(by_key) != set(schedule):
        raise ValueError("unexpected, duplicate or missing scheduled slots")
    errors = []
    seen = {}
    for row in rows:
        if row["outcome"] not in MEASURED:
            continue
        bag = tuple(sorted(value for name, value in row["bag_sha256"].items() if name != "metadata.yaml"))
        for signature in (row["run_id"], bag):
            if signature in seen:
                other = seen[signature]
                errors.append([other["mission"], other["arm"], other["repeat"], row["mission"],
                               row["arm"], row["repeat"], "reused run or bag"])
                other["outcome"] = row["outcome"] = "unknown"
            else:
                seen[signature] = row
    def counts():
        return {arm: dict(Counter(r["outcome"] for r in rows if r["arm"] == arm))
                for arm in dict.fromkeys(j[1] for j in schedule)}
    if mode != "primary":
        return {"mode": mode, "counts": counts(), "integrity_errors": errors}
    missions = [policy["mission_by_family"][family] for family in policy["families"]]
    per_mission = []
    relaxed = []
    times = []
    for family, mission in zip(policy["families"], missions):
        pairs = []
        wider = []
        for repeat in range(policy["repeats_by_family"][family]):
            a, b = [by_key[mission, arm, repeat] for arm in policy["primary_arms"]]
            if a["outcome"] in MEASURED and b["outcome"] in MEASURED and a["shared_configuration"] != b["shared_configuration"]:
                errors.append([mission, repeat, "paired environment or shared navigation parameters differ"])
                a["outcome"] = b["outcome"] = "unknown"
            pairs.append((a["outcome"], b["outcome"]))
            wider.append(tuple("success" if r["outcome"] == "arrival_outside_radius" and
                               r["physical_goal_error_m"] <= policy["sensitivity_arrival_radius_m"]
                               else r["outcome"] for r in (a, b)))
            if pairs[-1] == ("success", "success"):
                times.append({"mission": mission, "repeat": repeat, "b1_s": a["elapsed_s"], "candidate_s": b["elapsed_s"],
                              "difference_s": b["elapsed_s"] - a["elapsed_s"]})
        per_mission.append(pairs)
        relaxed.append(wider)
    metrics = {
        "dynamic_completion": paired_metric(per_mission[1:], "success", policy),
        "all_contacts": paired_metric(per_mission, "collision", policy),
        "static_completion": paired_metric(per_mission[:1], "success", policy),
        "static_timeout": paired_metric(per_mission[:1], "timeout", policy),
    }
    complete = all(r["outcome"] in MEASURED for r in rows)
    decision = "insufficient"
    if complete:
        gain, contact, static, timeout = (metrics[k] for k in metrics)
        meets = (gain["paired_estimate"] >= policy["required_dynamic_completion_gain"]
                 and gain["interval_95"][0] > 0 and contact["interval_95"][1] <= policy["maximum_contact_increase"]
                 and static["interval_95"][0] >= -policy["maximum_static_completion_loss"]
                 and timeout["interval_95"][1] <= policy["maximum_static_timeout_increase"])
        if meets:
            decision = "meets_preregistered_thresholds_on_this_warehouse"
        elif (gain["interval_95"][1] < policy["required_dynamic_completion_gain"]
              or contact["interval_95"][0] > policy["maximum_contact_increase"]
              or static["interval_95"][1] < -policy["maximum_static_completion_loss"]
              or timeout["interval_95"][0] > policy["maximum_static_timeout_increase"]):
            decision = "does_not_meet_preregistered_thresholds"
    sensitivity = {"physical_radius_m": policy["sensitivity_arrival_radius_m"],
                   "dynamic_completion": paired_metric(relaxed[1:], "success", policy),
                   "static_completion": paired_metric(relaxed[:1], "success", policy)}
    return {"mode": mode, "counts": counts(), "integrity_errors": errors, "missions_in_order": missions, "metrics": metrics,
            "arrival_radius_sensitivity": sensitivity,
            "paired_success_times": times, "decision": decision}
