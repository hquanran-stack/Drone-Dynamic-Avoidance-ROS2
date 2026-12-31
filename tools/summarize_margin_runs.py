#!/usr/bin/env python3
"""Summarize fixed-timing UAST margin trials and compare two configurations."""

import argparse
import csv
import json
import math
import re
from collections import Counter
from datetime import datetime
from pathlib import Path


REPO = Path(__file__).resolve().parent.parent
OUTPUTS = REPO.parent
OBS = ("dyn_box_west", "dyn_ped_west", "dyn_box_doorway", "dyn_ped_east", "dyn_box_east")
WINDOW_START = 3.0
WINDOW_END = 40.0


def load_json(path, default=None):
    try:
        return json.loads(path.read_text())
    except (OSError, json.JSONDecodeError):
        return default


def load_contacts(path):
    events = []
    try:
        for line in path.read_text().splitlines():
            if line.strip():
                events.append(json.loads(line))
    except (OSError, json.JSONDecodeError):
        pass
    return events


def classify_contact(event):
    other = event.get("other", "")
    if other.startswith("dyn_"):
        return "dynamic"
    if other.startswith("fpv_gate"):
        return "gate"
    if other == "ground":
        return "ground"
    if "target" in other:
        return "target"
    return "other"


def follower_rtf(text):
    """Estimate simulation RTF from wall-clock log stamps and printed sim times."""
    pairs = []
    for match in re.finditer(r"\[(\d{9,}\.\d+)\].*?immediate exit search:.*?\bat ([\d.]+) s", text):
        pairs.append((float(match.group(1)), float(match.group(2))))
    if len(pairs) < 2:
        return None
    pairs.sort()
    # Find a long-span pair whose implied rate is plausible.
    best = None
    for i in range(len(pairs)):
        for j in range(i + 1, len(pairs)):
            wall = pairs[j][0] - pairs[i][0]
            sim = pairs[j][1] - pairs[i][1]
            if wall >= 8.0 and sim > 0:
                rate = sim / wall
                if 0.2 < rate < 2.0 and (best is None or wall > best[0]):
                    best = (wall, rate)
    return None if best is None else round(best[1], 3)


def gate_events(text):
    passed = []
    for match in re.finditer(
        r"PASSED: gate clearance verified in ([0-9.]+)s exit side=([-0-9.]+) sim=([0-9.]+)", text
    ):
        passed.append(
            {"duration_s": float(match.group(1)), "side": float(match.group(2)),
             "sim_s": float(match.group(3))}
        )
    align = re.findall(r"ALIGN: locked measured gate .*? sim=([0-9.]+)", text)
    return passed, [float(value) for value in align]


def summarize_run(run_dir, record=None):
    manifest = record or load_json(run_dir / "manifest.json", {})
    summary = load_json(run_dir / "summary.json", {})
    contacts = load_contacts(run_dir / "contacts.jsonl")
    flight_path = run_dir / "flight.csv"
    rows = []
    if flight_path.is_file():
        with flight_path.open() as stream:
            rows = list(csv.DictReader(stream))
    sim_log_path = run_dir / "drone_sim.log"
    sim_log = sim_log_path.read_text(errors="ignore") if sim_log_path.is_file() else ""
    follower_path = run_dir / "drone_follower.log"
    follower_log = follower_path.read_text(errors="ignore") if follower_path.is_file() else ""

    tracker_contacts = [event for event in contacts if event.get("craft") == "tracker"]
    target_contacts = [event for event in contacts if event.get("craft") == "target"]
    tracker_dyn = [event for event in tracker_contacts if classify_contact(event) == "dynamic"]
    tracker_gate = [event for event in tracker_contacts if classify_contact(event) == "gate"]
    tracker_ground = [event for event in tracker_contacts if classify_contact(event) == "ground"]
    tracker_other = [event for event in tracker_contacts
                     if classify_contact(event) not in ("dynamic", "gate", "ground")]
    target_dyn = [event for event in target_contacts if classify_contact(event) == "dynamic"]

    last_s = float(summary.get("last_s", rows[-1]["sim_s"] if rows else 0.0) or 0.0)
    window_end = min(WINDOW_END, last_s)
    window = [row for row in rows
              if WINDOW_START <= float(row["sim_s"]) <= window_end]
    if not window:
        window = rows

    gap_column = {}
    min_gap_at = None
    target_gap_column = {}
    target_min_gap_at = None
    for row in rows:
        try:
            t = float(row["sim_s"])
        except (KeyError, ValueError):
            continue
        for name in OBS:
            value = row.get(name, "")
            if value == "":
                continue
            gap = float(value)
            gap_column[name] = min(gap_column.get(name, math.inf), gap)
            if min_gap_at is None or gap < min_gap_at[0]:
                min_gap_at = (gap, t, name, row.get("guard", ""))
        for name in OBS:
            value = row.get("target_" + name, "")
            if value == "":
                continue
            gap = float(value)
            target_gap_column[name] = min(target_gap_column.get(name, math.inf), gap)
            if target_min_gap_at is None or gap < target_min_gap_at[0]:
                target_min_gap_at = (gap, t, name)

    low_10 = low_20 = 0
    for row in rows:
        values = []
        for name in OBS:
            try:
                values.append(float(row[name]))
            except (KeyError, ValueError):
                pass
        if values:
            gap = min(values)
            low_10 += gap < 0.10
            low_20 += gap < 0.20

    mission = Counter(row.get("mission", "") for row in window)
    ranges = [float(row["range_xy"]) for row in window if row.get("range_xy") not in (None, "")]
    speeds = [float(row["speed_xy"]) for row in window if row.get("speed_xy") not in (None, "")]
    target_speeds = []
    target_motion_pairs = []
    for previous, current in zip(window, window[1:]):
        dt = float(current["sim_s"]) - float(previous["sim_s"])
        if dt <= 0:
            continue
        try:
            dx = float(current["target_x"]) - float(previous["target_x"])
            dy = float(current["target_y"]) - float(previous["target_y"])
        except (KeyError, ValueError):
            continue
        speed = math.hypot(dx, dy) / dt
        target_speeds.append(speed)
        target_motion_pairs.append((float(current["sim_s"]), speed))
    # The target waits at its hover point until the tracker is ready.
    target_motion_start = next((t for t, speed in target_motion_pairs if speed > 0.50), None)
    if target_motion_start is None:
        target_motion_start = WINDOW_START
    active = [row for row in rows
              if target_motion_start <= float(row["sim_s"]) <= window_end]
    active_mission = Counter(row.get("mission", "") for row in active)
    active_ranges = [float(row["range_xy"]) for row in active if row.get("range_xy") not in (None, "")]
    active_speeds = [float(row["speed_xy"]) for row in active if row.get("speed_xy") not in (None, "")]
    moving_target_speeds = [speed for speed in target_speeds if speed > 0.30]
    passed, aligns = gate_events(sim_log)
    first_gate = min((event["sim_s"] for event in passed), default=None)
    guard = summary.get("guard_samples") or dict(Counter(row.get("guard", "") for row in rows))
    owners = Counter(re.findall(r"Flight owner: ([A-Z_]+)", sim_log))
    return {
        "name": manifest.get("name", run_dir.name),
        "phase": manifest.get("phase", 0.0),
        "speed": manifest.get("speed", 0.0),
        "repeat": manifest.get("repeat", 1),
        "wall_seconds": manifest.get("wall_seconds"),
        "sim_end": round(last_s, 3),
        "sample_count": len(rows),
        "tracker_dynamic_contacts": tracker_dyn,
        "tracker_gate_contacts": tracker_gate,
        "tracker_ground_contacts": len(tracker_ground),
        "tracker_other_contacts": tracker_other,
        "target_dynamic_contacts": target_dyn,
        "min_gap_by_obstacle_m": {k: round(v, 3) for k, v in sorted(gap_column.items())},
        "min_dynamic_gap_m": round(min_gap_at[0], 3) if min_gap_at else None,
        "min_dynamic_gap_at": (
            {"sim_s": round(min_gap_at[1], 3), "obstacle": min_gap_at[2], "guard": min_gap_at[3]}
            if min_gap_at else None
        ),
        "min_target_gap_by_obstacle_m": {
            k: round(v, 3) for k, v in sorted(target_gap_column.items())
        },
        "min_target_gap_m": round(target_min_gap_at[0], 3) if target_min_gap_at else None,
        "min_target_gap_at": (
            {"sim_s": round(target_min_gap_at[1], 3), "obstacle": target_min_gap_at[2]}
            if target_min_gap_at else None
        ),
        "low_margin_samples": {"lt_0.10": low_10, "lt_0.20": low_20},
        "tracking_ratio": round(mission.get("TRACKING", 0) / len(window), 4) if window else None,
        "mission_counts": dict(mission),
        "mean_range_m": round(sum(ranges) / len(ranges), 3) if ranges else None,
        "mean_speed_mps": round(sum(speeds) / len(speeds), 3) if speeds else None,
        "moving_window_s": [round(target_motion_start, 2), round(window_end, 3)],
        "tracking_ratio_moving": (
            round(active_mission.get("TRACKING", 0) / len(active), 4) if active else None
        ),
        "mean_range_moving_m": round(sum(active_ranges) / len(active_ranges), 3) if active_ranges else None,
        "mean_speed_moving_mps": round(sum(active_speeds) / len(active_speeds), 3) if active_speeds else None,
        "mean_target_speed_mps": (
            round(sum(target_speeds) / len(target_speeds), 3) if target_speeds else None
        ),
        # The target waits at its start point until the tracker has taken off and
        # closed in, so report the speed while it is actually moving as well.
        "mean_moving_target_speed_mps": (
            round(sum(moving_target_speeds) / len(moving_target_speeds), 3)
            if moving_target_speeds else None
        ),
        "first_gate_passed_sim_s": first_gate,
        "gates_passed": len(passed),
        "gates_passed_sim_s": [round(event["sim_s"], 2) for event in passed],
        "gate_align_count": len(aligns),
        "overflight_requests": len(re.findall(r"Overflight requested", sim_log)),
        "yield_intervals": summary.get("yield_intervals"),
        "guard_samples": dict(guard),
        "owner_counts": dict(owners),
        "rtf_estimate": follower_rtf(follower_log),
        "window_s": [WINDOW_START, round(window_end, 3)],
    }


def load_tag(tag_dir):
    manifest = load_json(tag_dir / "manifest.json", {})
    records = {record["name"]: record for record in manifest.get("runs", [])
               if isinstance(record, dict) and "name" in record}
    runs = []
    runs_dir = tag_dir / "runs"
    for run_dir in sorted(runs_dir.glob("p*")):
        if (run_dir / "summary.json").is_file() or (run_dir / "flight.csv").is_file():
            runs.append(summarize_run(run_dir, records.get(run_dir.name)))
    return {
        "tag": manifest.get("tag", tag_dir.name),
        "manifest": manifest,
        "runs": runs,
    }


def mean(values):
    values = [value for value in values if value is not None]
    return sum(values) / len(values) if values else None


def aggregate(tag):
    runs = tag["runs"]
    dyn_events = [(run["phase"], run["speed"], event)
                  for run in runs for event in run["tracker_dynamic_contacts"]]
    gate_events_ = [(run["phase"], run["speed"], event)
                    for run in runs for event in run["tracker_gate_contacts"]]
    target_dyn_events = [(run["phase"], run["speed"], event)
                         for run in runs for event in run["target_dynamic_contacts"]]
    min_gaps = [run["min_dynamic_gap_m"] for run in runs if run["min_dynamic_gap_m"] is not None]
    target_gaps = [run["min_target_gap_m"] for run in runs
                   if run["min_target_gap_m"] is not None]
    worst = min(
        (run for run in runs if run["min_dynamic_gap_m"] is not None),
        key=lambda run: run["min_dynamic_gap_m"], default=None,
    )
    worst_target = min(
        (run for run in runs if run["min_target_gap_m"] is not None),
        key=lambda run: run["min_target_gap_m"], default=None,
    )
    return {
        "tag": tag["tag"],
        "runs": len(runs),
        "contact_free_runs": sum(
            not run["tracker_dynamic_contacts"] and not run["tracker_gate_contacts"] for run in runs
        ),
        "target_contact_free_runs": sum(not run["target_dynamic_contacts"] for run in runs),
        "tracker_dynamic_contacts": len(dyn_events),
        "tracker_dynamic_contact_events": [
            {"phase": phase, "speed": speed, **event} for phase, speed, event in dyn_events
        ],
        "tracker_gate_contacts": len(gate_events_),
        "tracker_gate_contact_events": [
            {"phase": phase, "speed": speed, **event} for phase, speed, event in gate_events_
        ],
        "worst_min_dynamic_gap_m": worst["min_dynamic_gap_m"] if worst else None,
        "worst_run": ({"name": worst["name"], "phase": worst["phase"], "speed": worst["speed"],
                       **worst["min_dynamic_gap_at"]} if worst else None),
        "mean_run_min_dynamic_gap_m": round(mean(min_gaps), 3) if min_gaps else None,
        "median_run_min_dynamic_gap_m": (
            round(sorted(min_gaps)[len(min_gaps) // 2], 3) if min_gaps else None
        ),
        "target_dynamic_contacts": len(target_dyn_events),
        "target_dynamic_contact_events": [
            {"phase": phase, "speed": speed, **event} for phase, speed, event in target_dyn_events
        ],
        "worst_min_target_gap_m": worst_target["min_target_gap_m"] if worst_target else None,
        "worst_target_run": (
            {"name": worst_target["name"], "phase": worst_target["phase"],
             "speed": worst_target["speed"], **worst_target["min_target_gap_at"]}
            if worst_target else None
        ),
        "mean_tracking_ratio": round(mean([run["tracking_ratio"] for run in runs]) or 0, 4),
        "min_tracking_ratio": min((run["tracking_ratio"] for run in runs), default=None),
        "mean_tracking_ratio_moving": round(
            mean([run["tracking_ratio_moving"] for run in runs]) or 0, 4),
        "mean_range_m": round(mean([run["mean_range_m"] for run in runs]) or 0, 3),
        "mean_speed_mps": round(mean([run["mean_speed_mps"] for run in runs]) or 0, 3),
        "mean_range_moving_m": round(mean([run["mean_range_moving_m"] for run in runs]) or 0, 3),
        "mean_speed_moving_mps": round(mean([run["mean_speed_moving_mps"] for run in runs]) or 0, 3),
        "mean_target_speed_mps": round(
            mean([run["mean_target_speed_mps"] for run in runs]) or 0, 3
        ),
        "mean_moving_target_speed_mps": round(
            mean([run["mean_moving_target_speed_mps"] for run in runs]) or 0, 3
        ),
        "mean_first_gate_sim_s": (
            round(mean([run["first_gate_passed_sim_s"] for run in runs]), 2)
            if any(run["first_gate_passed_sim_s"] is not None for run in runs) else None
        ),
        "median_first_gate_sim_s": (
            round(sorted(value for value in (run["first_gate_passed_sim_s"] for run in runs)
                         if value is not None)[len([run for run in runs if run["first_gate_passed_sim_s"] is not None]) // 2], 2)
            if any(run["first_gate_passed_sim_s"] is not None for run in runs) else None
        ),
        "total_low_margin_samples_lt_010": sum(run["low_margin_samples"]["lt_0.10"] for run in runs),
        "total_low_margin_samples_lt_020": sum(run["low_margin_samples"]["lt_0.20"] for run in runs),
        "mean_rtf": (
            round(mean([run["rtf_estimate"] for run in runs]), 3)
            if any(run["rtf_estimate"] is not None for run in runs) else None
        ),
        "guard_totals": dict(sum((Counter(run["guard_samples"]) for run in runs), Counter())),
        "by_speed": {},
        "by_phase": {},
    }


def grouped(tag, key):
    result = {}
    for value in sorted({run[key] for run in tag["runs"]}):
        subset = [run for run in tag["runs"] if run[key] == value]
        gaps = [run["min_dynamic_gap_m"] for run in subset if run["min_dynamic_gap_m"] is not None]
        target_gaps = [run["min_target_gap_m"] for run in subset
                       if run["min_target_gap_m"] is not None]
        result[str(value)] = {
            "runs": len(subset),
            "tracker_dynamic_contacts": sum(len(run["tracker_dynamic_contacts"]) for run in subset),
            "tracker_gate_contacts": sum(len(run["tracker_gate_contacts"]) for run in subset),
            "worst_min_dynamic_gap_m": min(gaps) if gaps else None,
            "target_dynamic_contacts": sum(len(run["target_dynamic_contacts"]) for run in subset),
            "worst_min_target_gap_m": min(target_gaps) if target_gaps else None,
            "mean_tracking_ratio": round(mean([run["tracking_ratio"] for run in subset]) or 0, 4),
            "mean_tracking_ratio_moving": round(
                mean([run["tracking_ratio_moving"] for run in subset]) or 0, 4),
            "mean_range_m": round(mean([run["mean_range_m"] for run in subset]) or 0, 3),
            "mean_speed_mps": round(mean([run["mean_speed_mps"] for run in subset]) or 0, 3),
            "mean_target_speed_mps": round(
                mean([run["mean_target_speed_mps"] for run in subset]) or 0, 3
            ),
            "mean_moving_target_speed_mps": round(
                mean([run["mean_moving_target_speed_mps"] for run in subset]) or 0, 3
            ),
            "mean_first_gate_sim_s": (
                round(mean([run["first_gate_passed_sim_s"] for run in subset]), 2)
                if any(run["first_gate_passed_sim_s"] is not None for run in subset) else None
            ),
        }
    return result


def fmt(value, digits=2, suffix=""):
    if value is None:
        return "—"
    if isinstance(value, float):
        return f"{value:.{digits}f}{suffix}"
    return f"{value}{suffix}"


def run_row(run):
    contacts = ",".join(sorted({event["other"] for event in run["tracker_dynamic_contacts"]})) or "—"
    gates = ",".join(sorted({event["other"] for event in run["tracker_gate_contacts"]})) or "—"
    target_contacts = ",".join(
        sorted({event["other"] for event in run["target_dynamic_contacts"]})
    ) or "—"
    gap = run["min_dynamic_gap_m"]
    at = run["min_dynamic_gap_at"]
    gap_text = fmt(gap, 2)
    if gap is not None and at is not None:
        gap_text += f" @{at['sim_s']:.1f}s {at['obstacle'].replace('dyn_', '')} ({at['guard']})"
    target_gap = run["min_target_gap_m"]
    target_at = run["min_target_gap_at"]
    target_gap_text = fmt(target_gap, 2)
    if target_gap is not None and target_at is not None:
        target_gap_text += (
            f" @{target_at['sim_s']:.1f}s {target_at['obstacle'].replace('dyn_', '')}"
        )
    return (
        f"| {run['phase']:g} | {run['speed']:g} | {run['sim_end']:.1f} | {contacts} | {gates} | "
        f"{gap_text} | {target_contacts} | {target_gap_text} | "
        f"{fmt(run['tracking_ratio'], 3)} | {fmt(run['mean_range_m'], 2)} | "
        f"{fmt(run['mean_speed_mps'], 2)} | {fmt(run['mean_target_speed_mps'], 2)} | "
        f"{fmt(run['first_gate_passed_sim_s'], 2)} | {fmt(run['rtf_estimate'], 2)} |"
    )


def render_tag(tag):
    lines = [
        f"## {tag['tag']}",
        "",
        "| phase | speed | sim_end | tracker/dyn contacts | tracker/gate contacts | min dyn gap (m) | "
        "target/dyn contacts | target gap (m) | tracking | mean range (m) | mean speed (m/s) | "
        "target speed (m/s) | first gate (sim s) | RTF |",
        "|---:|---:|---:|---|---|---|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    lines.extend(run_row(run) for run in tag["runs"])
    lines.append("")
    agg = tag["aggregate"]
    lines += [
        f"- runs: **{agg['runs']}**, contact-free (tracker vs dyn/gate): **{agg['contact_free_runs']}**",
        f"- tracker dynamic contacts: **{agg['tracker_dynamic_contacts']}**, "
        f"tracker gate contacts: **{agg['tracker_gate_contacts']}**",
        f"- target dynamic contacts: **{agg['target_dynamic_contacts']}**; "
        f"target-contact-free runs: **{agg['target_contact_free_runs']}/{agg['runs']}**, "
        f"worst target gap: **{fmt(agg['worst_min_target_gap_m'], 2)} m**",
        f"- worst minimum dynamic gap: **{fmt(agg['worst_min_dynamic_gap_m'], 2)} m** "
        + (f"({agg['worst_run']['name']} @ {agg['worst_run'].get('sim_s')} s, "
           f"{agg['worst_run'].get('obstacle')})" if agg["worst_run"] else ""),
        f"- mean/median per-run min gap: {fmt(agg['mean_run_min_dynamic_gap_m'], 2)} / "
        f"{fmt(agg['median_run_min_dynamic_gap_m'], 2)} m",
        f"- low-margin samples: {agg['total_low_margin_samples_lt_010']} below 0.10 m, "
        f"{agg['total_low_margin_samples_lt_020']} below 0.20 m",
        f"- mean tracking ratio: {fmt(agg['mean_tracking_ratio'], 3)}; "
        f"mean range: {fmt(agg['mean_range_m'], 2)} m; mean speed: {fmt(agg['mean_speed_mps'], 2)} m/s; "
        f"mean target speed (all / moving): {fmt(agg['mean_target_speed_mps'], 2)} / {fmt(agg['mean_moving_target_speed_mps'], 2)} m/s",
        f"- first gate PASSED: mean {fmt(agg['mean_first_gate_sim_s'], 2)} s, median "
        f"{fmt(agg['median_first_gate_sim_s'], 2)} s",
        f"- guard totals: {agg['guard_totals']}",
        f"- RTF: mean {fmt(agg['mean_rtf'], 3)} (from follower wall/sim stamps; run start excluded)",
        "",
    ]
    return lines


def compare_block(tags, aggregates):
    names = [tag["tag"] for tag in tags]
    lines = ["## Comparison", "", "| metric | " + " | ".join(names) + " |", "|---|" + "---:|" * len(names)]
    metrics = [
        ("runs", "runs", None),
        ("contact-free runs", "contact_free_runs", None),
        ("tracker dynamic contacts", "tracker_dynamic_contacts", None),
        ("tracker gate contacts", "tracker_gate_contacts", None),
        ("target dynamic contacts", "target_dynamic_contacts", None),
        ("target-contact-free runs", "target_contact_free_runs", None),
        ("worst min dynamic gap (m)", "worst_min_dynamic_gap_m", 2),
        ("worst target dynamic gap (m)", "worst_min_target_gap_m", 2),
        ("mean per-run min gap (m)", "mean_run_min_dynamic_gap_m", 2),
        ("median per-run min gap (m)", "median_run_min_dynamic_gap_m", 2),
        ("<0.10 m samples", "total_low_margin_samples_lt_010", None),
        ("<0.20 m samples", "total_low_margin_samples_lt_020", None),
        ("tracking ratio", "mean_tracking_ratio", 3),
        ("tracking ratio (after target starts)", "mean_tracking_ratio_moving", 3),
        ("mean range (m)", "mean_range_m", 2),
        ("mean speed (m/s)", "mean_speed_mps", 2),
        ("mean target speed (m/s)", "mean_target_speed_mps", 2),
        ("mean moving target speed (m/s)", "mean_moving_target_speed_mps", 2),
        ("first gate mean (sim s)", "mean_first_gate_sim_s", 2),
        ("first gate median (sim s)", "median_first_gate_sim_s", 2),
        ("mean RTF", "mean_rtf", 3),
    ]
    for label, key, digits in metrics:
        values = [fmt(aggregate.get(key), digits) if digits else
                  ("—" if aggregate.get(key) is None else str(aggregate.get(key)))
                  for aggregate in aggregates]
        lines.append(f"| {label} | " + " | ".join(values) + " |")
    lines.append("")
    return lines


def render(tags):
    lines = ["# UAST dynamic-margin validation", "",
             f"Generated {datetime.now().strftime('%Y-%m-%d %H:%M:%S')} "
             f"(tracking/range window {WINDOW_START:g}–{WINDOW_END:g} s simulation).", ""]
    lines += compare_block(tags, [tag["aggregate"] for tag in tags])
    for tag in tags:
        lines += render_tag(tag)
        lines += ["### By speed", "",
                  "| speed | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | "
                  "tracking | range | speed | target speed | first gate |",
                  "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for value, item in tag["aggregate"]["by_speed"].items():
            lines.append(
                f"| {value} | {item['runs']} | {item['tracker_dynamic_contacts']} | "
                f"{item['tracker_gate_contacts']} | {fmt(item['worst_min_dynamic_gap_m'], 2)} | "
                f"{item['target_dynamic_contacts']} | {fmt(item['worst_min_target_gap_m'], 2)} | "
                f"{fmt(item['mean_tracking_ratio'], 3)} | {fmt(item['mean_range_m'], 2)} | "
                f"{fmt(item['mean_speed_mps'], 2)} | {fmt(item['mean_target_speed_mps'], 2)}/{fmt(item['mean_moving_target_speed_mps'], 2)} | "
                f"{fmt(item['mean_first_gate_sim_s'], 2)} |"
            )
        lines += ["", "### By phase", "",
                  "| phase | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | "
                  "tracking | range | speed | target speed | first gate |",
                  "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for value, item in tag["aggregate"]["by_phase"].items():
            lines.append(
                f"| {value} | {item['runs']} | {item['tracker_dynamic_contacts']} | "
                f"{item['tracker_gate_contacts']} | {fmt(item['worst_min_dynamic_gap_m'], 2)} | "
                f"{item['target_dynamic_contacts']} | {fmt(item['worst_min_target_gap_m'], 2)} | "
                f"{fmt(item['mean_tracking_ratio'], 3)} | {fmt(item['mean_range_m'], 2)} | "
                f"{fmt(item['mean_speed_mps'], 2)} | {fmt(item['mean_target_speed_mps'], 2)}/{fmt(item['mean_moving_target_speed_mps'], 2)} | "
                f"{fmt(item['mean_first_gate_sim_s'], 2)} |"
            )
        lines.append("")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=OUTPUTS / "margin-validation")
    parser.add_argument("--tags", nargs="+")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.tags:
        tag_dirs = [args.root / tag for tag in args.tags]
    else:
        tag_dirs = sorted(path.parent for path in args.root.glob("*/manifest.json"))
    tags = [load_tag(path) for path in tag_dirs]
    for tag in tags:
        tag["aggregate"] = aggregate(tag)
        tag["aggregate"]["by_speed"] = grouped(tag, "speed")
        tag["aggregate"]["by_phase"] = grouped(tag, "phase")
    if not tags:
        raise SystemExit("no tags found")
    markdown = render(tags)
    out = args.out or args.root / "comparison.md"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(markdown)
    payload = {
        "generated": datetime.now().isoformat(timespec="seconds"),
        "tags": {tag["tag"]: {"aggregate": tag["aggregate"], "runs": tag["runs"]} for tag in tags},
    }
    out.with_suffix(".json").write_text(json.dumps(payload, indent=2))
    print(markdown)
    print(f"\nwrote {out} and {out.with_suffix('.json')}")


if __name__ == "__main__":
    main()
