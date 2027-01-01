#!/usr/bin/env python3
"""Evaluate the cells in a folder: the authors' log (.txt) and the independent recording (.npz)."""
import json
import os
import sys

import numpy as np
from scipy.stats import mannwhitneyu

DT, R_SUM, R_ROBOT, R_PLAN = 0.2, 0.3 + 0.325, 0.325, 0.4 + 0.325


def read_log(path):
    data = {}
    with open(path, encoding="utf-8") as f:
        while True:
            head = f.readline().split()
            if len(head) < 3:  # the file ends with a line "-1"
                return data
            name, dim, n = head[0].rstrip(":"), int(head[1]), int(head[2])
            rows = np.array([[float(v) for v in f.readline().split()] for _ in range(n)]).reshape(n, dim)
            data[name] = rows[:, 0] if dim == 1 else rows


def wilson(k, n, z=1.96):
    p, d = k / n, 1 + z * z / n
    c, h = p + z * z / (2 * n), z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return 100 * (c - h) / d, 100 * (c + h) / d


def own_runs(rec, n):
    """Duration, minimum distance and lateral range of each run from the recording alone."""
    robot, peds, cmds = rec["robot"], rec["peds"].reshape(-1, 9), rec["cmds"]
    edges = np.concatenate([[0.0], rec["resets"].reshape(-1, 2)[:, 0]])
    if len(edges) < n + 1:  # the planner aborts at its last reset, so that message can be missing
        edges = np.append(edges, robot[-1, 0] + 1)
    out = []
    for a, b in zip(edges[:n], edges[1:n + 1]):
        if b - a < 0.5:
            out.append({})
            continue
        r = robot[(robot[:, 0] > a + 0.05) & (robot[:, 0] <= b)]
        c = cmds[(cmds[:, 0] > a + 0.05) & (cmds[:, 0] <= b)]
        q = peds[(peds[:, 0] > a + 0.05) & (peds[:, 0] <= b)]
        go = c[c[:, 1] > 0.01, 0]
        t0 = go[0] if len(go) else np.inf
        keep = [t for t in go if (c[(c[:, 0] >= t) & (c[:, 0] <= t + 0.25), 1] > 0.01).all()]  # not the pulse after a reset
        goal = r[(r[:, 1] > 25.0) & (r[:, 0] > t0), 0]
        dmin = dmin_all = np.inf
        start = []
        if len(q):
            idx = np.clip(np.searchsorted(r[:, 0], q[:, 0]), 0, len(r) - 1)
            d = np.hypot(r[idx, 1] - q[:, 2], r[idx, 2] - q[:, 3])
            dmin_all, dmin = d.min(), d[q[:, 0] > a + 1.0].min()
            first = q[q[:, 0] == q[0, 0]]
            start = first[np.argsort(first[:, 1]), 2:4].round(3).tolist()
        out.append({"duration": float(goal[0] - t0) if len(goal) else float("nan"),
                    "duration_kept": float(goal[0] - keep[0]) if len(goal) and keep else float("nan"), "dmin": float(dmin),
                    "dmin_all": float(dmin_all), "ymax": float(np.abs(r[:, 2]).max()), "start": start,
                    "loop_hz": float((len(c) - 1) / (c[-1, 0] - c[0, 0])) if len(c) > 2 else 0.0})
    return out


def plan_check(rec):
    """Dynamics and distance to the predictions of the published (selected) plans."""
    plans, times, peds = rec["plans"], rec["plan_times"], rec["peds"].reshape(-1, 9)
    if not len(plans):
        return {}
    step = np.diff(plans, axis=1)
    v = np.hypot(step[..., 0], step[..., 1]) / DT
    acc = np.abs(np.diff(v, axis=1)) / DT
    turn = np.abs(np.diff(np.unwrap(np.arctan2(step[..., 1], step[..., 0]), axis=1), axis=1)) / DT
    turn[(v[:, 1:] < 0.3) | (v[:, :-1] < 0.3)] = 0  # the direction of a standing robot is not defined by its path
    res = {"plans": len(plans), "speed_ok": 100 * float(np.mean(v.max(1) <= 3.0 * 1.05)),
           "accel_ok": 100 * float(np.mean(acc.max(1) <= 2.0 * 1.05)), "turn_ok": 100 * float(np.mean(turn.max(1) <= 0.8 * 1.05))}
    if len(peds):
        stamps, k, best = np.unique(peds[:, 8]), np.arange(29)[None, :, None] / 28.0, []
        for plan, t in zip(plans, times):
            j, vals = np.searchsorted(stamps, t, side="right"), []
            for s in stamps[max(0, j - 3):j]:  # the planner used one of the last messages
                m = peds[np.searchsorted(peds[:, 8], s):np.searchsorted(peds[:, 8], s, side="right")]
                pos = m[:, None, 4:6] + (m[:, None, 6:8] - m[:, None, 4:6]) * k
                vals.append(np.linalg.norm(pos - plan[None], axis=2).min())
            if vals:
                best.append(max(vals))
        res.update(plan_dist_ok=100 * float(np.mean(np.array(best) >= R_PLAN * 0.95)), plan_dist_p1=float(np.percentile(best, 1)))
    return res


def cell(folder, name):
    log, rec = read_log(f"{folder}/{name}.txt"), np.load(f"{folder}/{name}.npz")
    dur, done = log["metric_duration"], log["metric_completed"] > 0.5
    ends, n = log["reset"].astype(int), len(dur)
    starts, real = np.append(0, ends[:-1]), dur > 0  # an entry of length 0 is a second reset at once, not a run
    hit = np.array([log.get("metric_collisions", np.zeros(0))[a:b].sum() > 0 for a, b in zip(starts, ends)])[real]
    own = [o for o, r in zip(own_runs(rec, n), real) if r]
    dur, done, entries, n = dur[real], done[real], n, int(real.sum())
    own_dur, dmin, ymax = (np.array([o[k] for o in own]) for k in ("duration", "dmin", "ymax"))
    kept = np.array([o["duration_kept"] for o in own])
    own_hit, wall = dmin < R_SUM, ymax > 3.5 - R_ROBOT
    safe = int(np.sum(~hit & ~wall))
    robot = rec["robot"]
    rtf = float((robot[-1, 0] - robot[0, 0]) / (robot[-1, 5] - robot[0, 5]))
    loop = 1000 * log["runtime_control_loop"]  # the log is in seconds
    res = {"cell": name, "runs": n, "double_resets": entries - n, "completed": int(done.sum()), "duration": float(dur[done].mean()),
           "std": float(dur[done].std(ddof=1)), "safe_pct": 100 * safe / n, "wilson": wilson(safe, n), "hits": int(hit.sum()),
           "own_hits": int(own_hit.sum()), "hit_agree_pct": 100 * float(np.mean(hit == own_hit)), "walls": int(wall.sum()),
           "outside_6m": int(np.sum(ymax > 3.0 - R_ROBOT)), "own_duration": float(np.nanmean(own_dur[done])),
           "dur_diff_max": float(np.nanmax(np.abs(own_dur - dur)[done])), "dur_agree_pct": 100 * float(np.mean(np.abs(own_dur - dur)[done] <= 0.3)),
           "kept_duration": float(np.nanmean(kept[done])), "kept_diff_max": float(np.nanmax(np.abs(kept - dur)[done])),
           "kept_agree_pct": 100 * float(np.mean(np.abs(kept - dur)[done] <= 0.3)), "loop_ms": float(loop.mean()), "loop_std": float(loop.std()),
           "loop_max": float(loop.max()), "over50_pct": 100 * float(np.mean(loop * rtf > 50)),
           "guidance_ms": 1000 * float(np.mean(log["runtime_guidance"])), "guidance_median_ms": 1000 * float(np.median(log["runtime_guidance"])),
           "infeasible_pct": 100 * float(np.mean(log["status"] > 2.5)),
           "loop_hz": float(np.median([o["loop_hz"] for o in own])),
           "rtf": rtf, "min_dist": float(dmin.min())}
    res.update(plan_check(rec))
    res["durations"], res["starts"] = dur[done].tolist(), [o["start"] for o in own]
    res["per_run"] = [[float(d), bool(h), o["duration"], o["dmin"], o["dmin_all"], o["ymax"]] for d, h, o in zip(dur, hit, own)]
    return res


def main():
    folder = sys.argv[1]
    names = sorted(f[:-4] for f in os.listdir(folder) if f.endswith(".npz") and os.path.exists(f"{folder}/{f[:-4]}.txt"))
    cells = {n: cell(folder, n) for n in names}
    for c in cells.values():
        print(json.dumps({k: (round(v, 2) if isinstance(v, float) else v) for k, v in c.items()
                          if k not in ("durations", "starts", "per_run", "wilson")}))
        print("   Wilson 95 %% of the safe share: %.0f-%.0f %%" % c["wilson"])
    for peds in ("4", "8", "12"):
        best = cells.get(f"tmpcpp_{peds}_cv")
        for m in ("lmpcc", "tmpc"):
            other = cells.get(f"{m}_{peds}_cv")
            if best and other:
                p = mannwhitneyu(best["durations"], other["durations"], alternative="less").pvalue
                pairs = [np.subtract(s, t) for s, t in zip(best["starts"], other["starts"])]
                same = np.mean(np.hypot(*np.concatenate(pairs).T) < 0.3)
                print(f"{peds} pedestrians: T-MPC++ shorter than {m}: U-test p = {p:.4f}; equal pedestrian starts {100 * same:.0f} %")
    with open(f"{folder}/summary.json", "w", encoding="utf-8") as f:
        json.dump(cells, f, indent=1)


if __name__ == "__main__":
    main()
