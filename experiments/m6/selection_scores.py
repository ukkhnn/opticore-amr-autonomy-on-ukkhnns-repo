"""Apply the frozen tie-break to a complete matrix of paired selection trials."""


def rank(rows, protocol):
    seeds = protocol["training_seeds"]
    keys = {(m, s, p) for m in protocol["missions"] for s in protocol["sensor_seeds"] for p in protocol["profiles"]}
    by_seed = {s: {} for s in seeds}
    for row in rows:
        key = row["mission"], row["sensor_seed"], row["profile"]
        target = by_seed[row["training_seed"]]
        if key not in keys or key in target:
            raise ValueError("unexpected or duplicate selection trial")
        target[key] = row
    if any(set(trials) != keys for trials in by_seed.values()):
        raise ValueError("selection matrix incomplete")
    if any(r["outcome"] not in {"success", "collision", "timeout"} for r in rows):
        return [], None
    common = sorted(k for k in keys if all(t[k]["outcome"] == "success" for t in by_seed.values()))
    scores = []
    for seed, trials in by_seed.items():
        scores.append({
            "seed": seed,
            "dynamic_success": sum(t["outcome"] == "success" for k, t in trials.items() if k[0] != "selection-static"),
            "collisions": sum(t["outcome"] == "collision" for t in trials.values()),
            "static_success": sum(t["outcome"] == "success" for k, t in trials.items() if k[0] == "selection-static"),
            "static_timeouts": sum(t["outcome"] == "timeout" for k, t in trials.items() if k[0] == "selection-static"),
            "common_successes": len(common),
            "common_success_time": sum(trials[k]["elapsed_s"] for k in common),
        })

    def sort_key(score):
        ordered = []
        for criterion in protocol["ranking"]:
            name, direction = criterion.rsplit("_", 1)
            ordered.append(-score[name] if direction == "desc" else score[name])
        return ordered

    scores.sort(key=sort_key)
    return scores, scores[0]["seed"]
