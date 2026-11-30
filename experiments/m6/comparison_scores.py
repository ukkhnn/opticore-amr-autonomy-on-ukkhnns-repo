"""Paired, mission-weighted outcomes for the frozen independent study."""
from collections import Counter
import numpy as np
from scipy.stats import beta

MEASURED = {"success", "collision", "timeout", "arrival_outside_radius"}


def paired_metric(groups, event, policy):
    """Bound every unknown over its original arm slot; bootstrap intact, observed pairs."""
    bounds = []
    contrasts = []
    discordant = []
    for pairs in groups:
        limits = []
        differences = []
        for control, candidate in pairs:
            a, b = [[int(outcome == event)] if outcome in MEASURED else [0, 1] for outcome in (control, candidate)]
            limits.append([min(b) - max(a), max(b) - min(a)])
            if len(a) == len(b) == 1:
                differences.append(b[0] - a[0])
        bounds.append(np.mean(limits, axis=0))
        contrasts.append(np.array(differences))
        discordant.append({"candidate_only": differences.count(1), "b1_only": differences.count(-1),
                           "known_pairs": len(differences)})
    result = {"worst_best": np.mean(bounds, axis=0).tolist(), "discordant_by_mission": discordant,
              "paired_estimate": None, "interval_95": None, "bootstrap_95": None,
              "finite_sample_95": None}
    if all(len(x) for x in contrasts):
        result["paired_estimate"] = float(np.mean([np.mean(x) for x in contrasts]))
        rng = np.random.default_rng(policy["bootstrap_seed"])
        n = policy["bootstrap_draws"]
        draws = np.stack([np.mean(x[rng.integers(len(x), size=(n, len(x)))], axis=1) for x in contrasts], axis=1)
        sampled = np.mean(draws, axis=1)
        result["bootstrap_95"] = np.quantile(sampled, [.025, .975]).tolist()
        # Simultaneously cover both discordance probabilities for every mission.
        tail = .05 / (4 * len(contrasts))
        def binomial_bounds(k, n):
            return (0. if k == 0 else float(beta.ppf(tail, k, n-k+1)),
                    1. if k == n else float(beta.ppf(1-tail, k+1, n-k)))
        exact = []
        for stratum in discordant:
            n = stratum["known_pairs"]
            up = binomial_bounds(stratum["candidate_only"], n)
            down = binomial_bounds(stratum["b1_only"], n)
            exact.append((up[0] - down[1], up[1] - down[0]))
        result["finite_sample_95"] = np.mean(exact, axis=0).tolist()
        result["interval_95"] = [min(result["bootstrap_95"][0], result["finite_sample_95"][0]),
                                 max(result["bootstrap_95"][1], result["finite_sample_95"][1])]
    return result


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
    missions = list(dict.fromkeys(job[0] for job in schedule))
    per_mission = []
    relaxed = []
    times = []
    for mission in missions:
        pairs = []
        wider = []
        for repeat in range(policy["repeats_per_family"]):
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
