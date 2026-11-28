"""Build the README's result tables from the JSON the simulator writes.

    python3 tools/report.py results/fuzz/baseline_phase1.json results/fuzz/full_stack.json
    python3 tools/report.py --suite results/scenario_results.json
    python3 tools/report.py --ablation results/ablation/*.json

Prints Markdown.
"""
import argparse, json, os


def fuzz_table(before_path, after_path):
    b = json.load(open(before_path))["summary"]
    a = json.load(open(after_path))["summary"]
    rows = ["| Scenario | Failures per 1000 (before) | Failures per 1000 (now) | Main failure modes now |",
            "|---|---|---|---|"]
    tb = ta = nb = na = 0
    for k in a:
        sb, sa = b.get(k, {}), a[k]
        modes = ", ".join(f"{m} {n}" for m, n in sorted(sa["by_failure"].items(), key=lambda x: -x[1])) or "-"
        rows.append(f"| `{k}` | {sb.get('failures_per_1000', '-')} | {sa['failures_per_1000']} | {modes} |")
        tb += sb.get("failed", 0); nb += sb.get("runs", 0)
        ta += sa["failed"]; na += sa["runs"]
    rows.append(f"| **all** | **{round(1000 * tb / max(nb, 1))}** ({tb}/{nb}) | **{round(1000 * ta / max(na, 1))}** ({ta}/{na}) | |")
    return "\n".join(rows)


def suite_table(path):
    d = json.load(open(path))
    runs = d["runs"]
    rows = ["| Scenario | Passed | Collisions | Min. pedestrian distance | Min. TTC | Max lane deviation | Mean time | Jerk (RMS) | Localization error (mean / max) | MOTA |",
            "|---|---|---|---|---|---|---|---|---|---|"]
    by = {}
    for r in runs:
        by.setdefault(r["scenario"], []).append(r)
    for k, rs in by.items():
        p = sum(1 for r in rs if r["passed"])
        coll = sum(max(r["collisions"], 0) for r in rs)
        ped = [r["min_ped_distance"] for r in rs if r["min_ped_distance"] >= 0]
        ttc = [r["min_ttc"] for r in rs if r["min_ttc"] >= 0]
        dev = max(r["lane_dev_max"] for r in rs)
        t = sum(r["time"] for r in rs) / len(rs)
        j = sum(r["jerk_rms"] for r in rs) / len(rs)
        le = sum(r.get("loc_err_mean", 0) for r in rs) / len(rs)
        lm = max(r.get("loc_err_max", 0) for r in rs)
        mota = [r["mota"] for r in rs if r.get("mota", -9) > -9]
        rows.append(f"| `{k}` | {p}/{len(rs)} | {coll} | {f'{min(ped):.2f} m' if ped else '-'} | {f'{min(ttc):.1f} s' if ttc else '-'} | "
                    f"{dev:.2f} m | {t:.1f} s | {j:.1f} m/s³ | {le:.2f} / {lm:.2f} m | {sum(mota)/len(mota):.2f} |")
    return "\n".join(rows)


def ablation_table(paths):
    rows = ["| Configuration | Failures per 1000 | Collisions | Ped. too close | Did not finish |", "|---|---|---|---|---|"]
    for p in paths:
        d = json.load(open(p))
        s = d["summary"]
        failed = sum(v["failed"] for v in s.values())
        runs = sum(v["runs"] for v in s.values())
        agg = {}
        for v in s.values():
            for m, n in v["by_failure"].items():
                agg[m] = agg.get(m, 0) + n
        name = os.path.basename(p).replace(".json", "")
        rows.append(f"| {name} | {round(1000 * failed / max(runs, 1))} ({failed}/{runs}) | {agg.get('collision', 0)} | "
                    f"{agg.get('pedestrian_too_close', 0)} | {agg.get('did_not_finish', 0)} |")
    return "\n".join(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*")
    ap.add_argument("--suite")
    ap.add_argument("--ablation", nargs="*")
    a = ap.parse_args()
    if a.suite:
        print(suite_table(a.suite))
    if a.ablation:
        print(ablation_table(a.ablation))
    if len(a.files) == 2:
        print(fuzz_table(*a.files))
