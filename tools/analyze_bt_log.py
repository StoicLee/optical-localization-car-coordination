import argparse
import math
import re
from dataclasses import dataclass
from pathlib import Path


POSE_RE = re.compile(
    r"^\(\s*([-+]?\d+(?:\.\d+)?)\s*,\s*([-+]?\d+(?:\.\d+)?)\s*,\s*([-+]?\d+(?:\.\d+)?)\s*\)\s*$"
)
YAW_RE = re.compile(r"^\s*[-+]?\d+(?:\.\d+)?\s*$")


@dataclass
class Sample:
    x: float
    y: float
    z: float
    yaw: float


def dist(a: Sample, b: Sample) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


def percentile(sorted_values, p: float) -> float:
    if not sorted_values:
        return 0.0
    if len(sorted_values) == 1:
        return sorted_values[0]
    idx = (len(sorted_values) - 1) * p
    lo = math.floor(idx)
    hi = math.ceil(idx)
    if lo == hi:
        return sorted_values[int(idx)]
    frac = idx - lo
    return sorted_values[lo] * (1.0 - frac) + sorted_values[hi] * frac


def parse_log(path: Path):
    lines = path.read_text(encoding="utf-8", errors="ignore").splitlines()
    samples = []
    segments = []
    current_segment = []
    pending_pose = None
    events = []

    for idx, raw in enumerate(lines, start=1):
        line = raw.strip()
        if not line:
            continue

        pose_match = POSE_RE.match(line)
        if pose_match:
            pending_pose = (
                float(pose_match.group(1)),
                float(pose_match.group(2)),
                float(pose_match.group(3)),
            )
            continue

        if pending_pose is not None and YAW_RE.match(line):
            sample = Sample(
                x=pending_pose[0],
                y=pending_pose[1],
                z=pending_pose[2],
                yaw=float(line),
            )
            samples.append(sample)
            current_segment.append(sample)
            pending_pose = None
            continue

        if "Destination updated, switching to NAVIGATION mode" in line:
            if current_segment:
                segments.append(current_segment)
                current_segment = []
            events.append((idx, line))
            pending_pose = None
            continue

        pending_pose = None

    if current_segment:
        segments.append(current_segment)

    return samples, segments, events


def metrics_for_segment(segment):
    if len(segment) < 2:
        return {
            "samples": len(segment),
            "path_len": 0.0,
            "net_disp": 0.0,
            "straightness": 0.0,
            "max_step": 0.0,
            "p95_step": 0.0,
            "big_jumps_20cm": 0,
            "big_jumps_40cm": 0,
            "terminal_radius": 0.0,
            "terminal_path": 0.0,
        }

    steps = [dist(segment[i - 1], segment[i]) for i in range(1, len(segment))]
    path_len = sum(steps)
    net_disp = dist(segment[0], segment[-1])
    straightness = (net_disp / path_len) if path_len > 1e-6 else 0.0
    sorted_steps = sorted(steps)

    tail = segment[-min(50, len(segment)) :]
    cx = sum(s.x for s in tail) / len(tail)
    cy = sum(s.y for s in tail) / len(tail)
    terminal_radius = max(math.hypot(s.x - cx, s.y - cy) for s in tail)
    terminal_path = sum(dist(tail[i - 1], tail[i]) for i in range(1, len(tail)))

    return {
        "samples": len(segment),
        "path_len": path_len,
        "net_disp": net_disp,
        "straightness": straightness,
        "max_step": max(steps),
        "p95_step": percentile(sorted_steps, 0.95),
        "big_jumps_20cm": sum(1 for s in steps if s > 0.20),
        "big_jumps_40cm": sum(1 for s in steps if s > 0.40),
        "terminal_radius": terminal_radius,
        "terminal_path": terminal_path,
    }


def overall_metrics(samples):
    if len(samples) < 2:
        return {}

    steps = [dist(samples[i - 1], samples[i]) for i in range(1, len(samples))]
    sorted_steps = sorted(steps)
    return {
        "samples": len(samples),
        "max_step": max(steps),
        "p95_step": percentile(sorted_steps, 0.95),
        "p99_step": percentile(sorted_steps, 0.99),
        "big_jumps_20cm": sum(1 for s in steps if s > 0.20),
        "big_jumps_40cm": sum(1 for s in steps if s > 0.40),
    }


def fmt(v):
    if isinstance(v, int):
        return str(v)
    return f"{v:.3f}"


def main():
    parser = argparse.ArgumentParser(description="Analyze legacy bluetooth trajectory log.")
    parser.add_argument("log_path", type=Path, help="Path to bt_legacy_session.log")
    args = parser.parse_args()

    samples, segments, events = parse_log(args.log_path)
    overall = overall_metrics(samples)

    print(f"log: {args.log_path}")
    print(f"events: {len(events)}")
    if overall:
        print("overall:")
        for key in (
            "samples",
            "max_step",
            "p95_step",
            "p99_step",
            "big_jumps_20cm",
            "big_jumps_40cm",
        ):
            print(f"  {key}: {fmt(overall[key])}")

    print(f"segments: {len(segments)}")
    for i, seg in enumerate(segments, start=1):
        m = metrics_for_segment(seg)
        print(f"segment {i}:")
        for key in (
            "samples",
            "path_len",
            "net_disp",
            "straightness",
            "max_step",
            "p95_step",
            "big_jumps_20cm",
            "big_jumps_40cm",
            "terminal_radius",
            "terminal_path",
        ):
            print(f"  {key}: {fmt(m[key])}")


if __name__ == "__main__":
    main()
