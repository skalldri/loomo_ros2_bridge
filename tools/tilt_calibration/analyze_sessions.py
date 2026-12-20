#!/usr/bin/env python3
"""Analyse the tilt-calibration sessions written by the app (BridgeConfig `tilt.log=true`).

Reads `tilt_sessions.jsonl` (one JSON object per completed session, see TiltCalibrationLogger.kt)
and, optionally, a `labels.csv` describing each session (see PROTOCOL.md):

    boot_id,session,orientation_deg,ref_roll_deg,ref_pitch_deg,note

and answers: does the base's tilt offset change between boots (fixed at power-up by Segway's
software), within a boot (temperature, tyres, head, spot), or neither (one configured offset fits)?

Standard library only (Python 3.8+):

    python analyze_sessions.py tilt_sessions.jsonl [--labels labels.csv] [--threshold-deg 0.2] [--json]

Angles are in degrees with the ROS signs the app uses: roll positive right side down, pitch
positive nose down. The session means already include BaseTilt's scale and sign correction and do
NOT include the configured offset (the records carry `configured_*_offset_deg` for reference).
"""

import argparse
import csv
import json
import math
import sys
from collections import OrderedDict

AXES = ("roll", "pitch")

# The balance controller sways about +-0.5 degree and a digital level reads to 0.1 degree, so a
# 60 s mean is good to a few hundredths; 0.2 degree is a difference worth acting on.
DEFAULT_THRESHOLD_DEG = 0.2
# A between-boot / within-boot mean-square ratio above this, with the variance above the
# threshold, is taken as a per-boot effect (rule of thumb; F(0.05) is ~2-4 for these sizes).
F_PER_BOOT = 4.0


def load_sessions(path):
    """Returns (records, problems). Malformed lines are skipped and reported, not fatal."""
    records, problems = [], []
    with open(path, "r", encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except ValueError as e:
                problems.append("line %d: not JSON (%s)" % (lineno, e))
                continue
            missing = [k for k in ("boot_id", "index", "roll_deg_mean", "pitch_deg_mean") if rec.get(k) is None]
            if missing:
                problems.append("line %d: missing %s" % (lineno, ", ".join(missing)))
                continue
            rec["_line"] = lineno
            records.append(rec)
    return records, problems


def _float_or_none(s):
    s = (s or "").strip()
    if not s:
        return None
    return float(s)


def load_labels(path):
    """Returns {(boot_id, session_index): label dict}. Boot ids may be abbreviated to a unique prefix."""
    labels = {}
    with open(path, "r", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            boot = (row.get("boot_id") or "").strip()
            if not boot or boot.startswith("#"):
                continue
            labels[(boot, int(row["session"]))] = {
                "orientation_deg": _float_or_none(row.get("orientation_deg")),
                "ref_roll_deg": _float_or_none(row.get("ref_roll_deg")),
                "ref_pitch_deg": _float_or_none(row.get("ref_pitch_deg")),
                "note": (row.get("note") or "").strip(),
            }
    return labels


def apply_labels(records, labels):
    """Attaches labels to records; a label's boot id may be a unique prefix of the full id."""
    boots = sorted({r["boot_id"] for r in records})
    unmatched = []
    for (boot_prefix, index), label in labels.items():
        matches = [b for b in boots if b.startswith(boot_prefix)]
        if len(matches) != 1:
            unmatched.append("%s/%d (%s)" % (boot_prefix, index, "no boot" if not matches else "ambiguous"))
            continue
        hit = [r for r in records if r["boot_id"] == matches[0] and int(r["index"]) == index]
        if not hit:
            unmatched.append("%s/%d (no such session)" % (boot_prefix, index))
            continue
        for r in hit:
            r["label"] = label
    return unmatched


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


def sample_sd(xs):
    if len(xs) < 2:
        return float("nan")
    m = mean(xs)
    return math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1))


def group_by_boot(records):
    """OrderedDict boot_id -> records, boots in file order (the file is appended across boots)."""
    boots = OrderedDict()
    for r in records:
        boots.setdefault(r["boot_id"], []).append(r)
    return boots


def one_way(groups):
    """One-way random-effects decomposition of session means grouped by boot.

    Returns dict with k (groups), n (values), grand mean, within-group SD (pooled), between-group
    SD (variance component, >= 0), the mean-square ratio F, or None where undefined.
    """
    groups = [g for g in groups if g]
    k = len(groups)
    n = sum(len(g) for g in groups)
    out = {"k": k, "n": n, "grand_mean": mean([x for g in groups for x in g]),
           "within_sd": None, "between_sd": None, "boot_means_sd": None, "f": None}
    if k >= 2:
        out["boot_means_sd"] = sample_sd([mean(g) for g in groups])
    df_w = n - k
    if df_w <= 0:
        return out
    ss_w = sum(sum((x - mean(g)) ** 2 for x in g) for g in groups)
    msw = ss_w / df_w
    out["within_sd"] = math.sqrt(msw)
    if k < 2:
        return out
    gm = out["grand_mean"]
    ss_b = sum(len(g) * (mean(g) - gm) ** 2 for g in groups)
    msb = ss_b / (k - 1)
    n0 = (n - sum(len(g) ** 2 for g in groups) / n) / (k - 1)
    out["between_sd"] = math.sqrt(max(0.0, (msb - msw) / n0))
    out["f"] = msb / msw if msw > 0 else float("inf")
    return out


def rotation_pairs(boot_records, axis):
    """Per boot, the 0/180 degree decomposition from labelled sessions.

    Turning the robot 180 degrees on the same spot flips the floor's contribution and keeps the
    robot's own offset: m0 = o + f, m180 = o - f, so o = (m0 + m180) / 2, f = (m0 - m180) / 2.
    """
    out = []
    for boot, recs in boot_records.items():
        at = {0: [], 180: []}
        for r in recs:
            lab = r.get("label") or {}
            o = lab.get("orientation_deg")
            if o is None:
                continue
            o = int(round(o)) % 360
            if o in at:
                at[o].append(r["%s_deg_mean" % axis])
        if at[0] and at[180]:
            m0, m180 = mean(at[0]), mean(at[180])
            out.append({"boot_id": boot, "m0": m0, "m180": m180,
                        "offset": (m0 + m180) / 2, "floor": (m0 - m180) / 2,
                        "n0": len(at[0]), "n180": len(at[180])})
    return out


def reference_offsets(records, axis):
    """offset = measured - reference, for sessions with a reference reading (level or IMU)."""
    out = []
    for r in records:
        ref = (r.get("label") or {}).get("ref_%s_deg" % axis)
        if ref is not None:
            out.append(r["%s_deg_mean" % axis] - ref)
    return out


def uptime_slope(boot_records, axis):
    """Pooled within-boot least-squares slope of the session mean against uptime, degrees/hour."""
    sxx = sxy = 0.0
    used = 0
    for recs in boot_records.values():
        pts = [(r["uptime_s"], r["%s_deg_mean" % axis]) for r in recs if r.get("uptime_s") is not None]
        if len(pts) < 2:
            continue
        mx = mean([p[0] for p in pts])
        my = mean([p[1] for p in pts])
        sxx += sum((x - mx) ** 2 for x, _ in pts)
        sxy += sum((x - mx) * (y - my) for x, y in pts)
        used += len(pts)
    if sxx <= 0:
        return None
    return {"deg_per_hour": sxy / sxx * 3600.0, "sessions": used}


def classify(stats, threshold):
    """One verdict per axis from the decomposition."""
    if stats["k"] < 2 or stats["within_sd"] is None:
        return "insufficient", "need sessions from at least 2 boots and at least 2 sessions in one boot"
    between, within, f = stats["between_sd"], stats["within_sd"], stats["f"]
    if between > threshold and f >= F_PER_BOOT:
        return "per_boot", ("the offset changes between boots (between-boot SD %.3f deg, within-boot SD "
                            "%.3f deg, F=%.1f): it looks fixed at power-up, so one configured offset cannot fit; "
                            "calibrate after each boot or find what sets it (power-on lean test)" % (between, within, f))
    if within > threshold:
        return "within_boot", ("the offset moves within a boot (within-boot SD %.3f deg): look for a state "
                               "dependence (spot, orientation, head, tyres, temperature) in the labels" % within)
    return "stable", ("stable (between-boot SD %.3f deg, within-boot SD %.3f deg, both under %.2f deg): one "
                      "configured offset fits" % (between, within, threshold))


def suggest_offset(records, pairs, axis):
    refs = reference_offsets(records, axis)
    if refs:
        return mean(refs), "mean of measured - reference over %d sessions" % len(refs)
    if pairs:
        return mean([p["offset"] for p in pairs]), "mean 0/180 degree offset over %d boots" % len(pairs)
    return (mean([r["%s_deg_mean" % axis] for r in records]),
            "grand mean of all sessions: only right if the floor is level (no reference or 180 degree pairs)")


def analyse(records, threshold=DEFAULT_THRESHOLD_DEG):
    boots = group_by_boot(records)
    result = {"sessions": len(records), "boots": len(boots), "threshold_deg": threshold,
              "per_boot": [], "axes": {}}
    for boot, recs in boots.items():
        row = {"boot_id": boot, "sessions": len(recs)}
        for axis in AXES:
            vals = [r["%s_deg_mean" % axis] for r in recs]
            row["%s_mean" % axis] = mean(vals)
            row["%s_sd" % axis] = sample_sd(vals)
        result["per_boot"].append(row)
    for axis in AXES:
        stats = one_way([[r["%s_deg_mean" % axis] for r in recs] for recs in boots.values()])
        verdict, why = classify(stats, threshold)
        pairs = rotation_pairs(boots, axis)
        offset, how = suggest_offset(records, pairs, axis)
        sway = [r.get("%s_deg_std" % axis) for r in records if r.get("%s_deg_std" % axis) is not None]
        result["axes"][axis] = {
            "stats": stats, "verdict": verdict, "why": why,
            "rotation_pairs": pairs,
            "reference_offsets": reference_offsets(records, axis),
            "uptime_slope": uptime_slope(boots, axis),
            "median_sway_sd": sorted(sway)[len(sway) // 2] if sway else None,
            "suggested_offset_deg": offset, "suggested_from": how,
        }
    return result


def _fmt(x, nd=3):
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return "-"
    return "%.*f" % (nd, x)


def report(result):
    lines = ["Tilt-calibration sessions: %d sessions from %d boots (threshold %.2f deg)"
             % (result["sessions"], result["boots"], result["threshold_deg"]), "",
             "%-12s %4s %10s %8s %10s %8s" % ("boot", "n", "roll_mean", "roll_sd", "pitch_mean", "pitch_sd")]
    for row in result["per_boot"]:
        lines.append("%-12s %4d %10s %8s %10s %8s" % (
            row["boot_id"][:12], row["sessions"], _fmt(row["roll_mean"]), _fmt(row["roll_sd"]),
            _fmt(row["pitch_mean"]), _fmt(row["pitch_sd"])))
    for axis in AXES:
        a = result["axes"][axis]
        s = a["stats"]
        lines += ["", "== %s ==" % axis,
                  "grand mean %s deg, between-boot SD %s, within-boot SD %s, F %s, median in-session sway SD %s"
                  % (_fmt(s["grand_mean"]), _fmt(s["between_sd"]), _fmt(s["within_sd"]), _fmt(s["f"], 1),
                     _fmt(a["median_sway_sd"])),
                  "verdict: %s: %s" % (a["verdict"], a["why"])]
        for p in a["rotation_pairs"]:
            lines.append("  0/180 boot %s: m0 %s (n=%d), m180 %s (n=%d) -> robot offset %s, floor %s"
                         % (p["boot_id"][:12], _fmt(p["m0"]), p["n0"], _fmt(p["m180"]), p["n180"],
                            _fmt(p["offset"]), _fmt(p["floor"])))
        if a["uptime_slope"]:
            lines.append("  drift with uptime: %s deg/hour (pooled within boots, %d sessions)"
                         % (_fmt(a["uptime_slope"]["deg_per_hour"]), a["uptime_slope"]["sessions"]))
        lines.append("  suggested tilt.%s_offset_deg = %s (%s)"
                     % (axis, _fmt(a["suggested_offset_deg"], 2), a["suggested_from"]))
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("sessions", help="tilt_sessions.jsonl pulled from the Loomo")
    ap.add_argument("--labels", help="labels.csv (boot_id,session,orientation_deg,ref_roll_deg,ref_pitch_deg,note)")
    ap.add_argument("--threshold-deg", type=float, default=DEFAULT_THRESHOLD_DEG,
                    help="smallest offset change worth acting on (default %(default)s)")
    ap.add_argument("--json", action="store_true", help="print the result as JSON instead of a report")
    args = ap.parse_args(argv)

    records, problems = load_sessions(args.sessions)
    for p in problems:
        print("warning: %s" % p, file=sys.stderr)
    if not records:
        print("no usable sessions in %s" % args.sessions, file=sys.stderr)
        return 1
    if args.labels:
        for u in apply_labels(records, load_labels(args.labels)):
            print("warning: label not matched: %s" % u, file=sys.stderr)
    result = analyse(records, args.threshold_deg)
    if args.json:
        print(json.dumps(result, indent=2, default=lambda o: None))
    else:
        print(report(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
