#!/usr/bin/env python3
"""Plot local and remote clean RTT from raw transport benchmark JSON files."""

import argparse
import json
import math
from pathlib import Path

PATHS = (
    ("dds", "tailscale-dds", "Direct DDS", "DDS over Tailscale"),
    ("zenoh", "zenoh", "Zenoh over TCP", "Zenoh over TCP"),
    ("mqtt", "mqtt", "MQTT · QoS 0", "MQTT · QoS 0"),
    ("rosbridge", "rosbridge", "rosbridge", "rosbridge"),
    ("livekit", "livekit", "LiveKit", "LiveKit"),
)
PERCENTILES = (
    (50, "#075daf", "o", "p50 · median"),
    (95, "#007b69", "s", "p95"),
    (99, "#713bb7", "D", "p99"),
)


def read_samples(directory, pattern):
    files = sorted(directory.glob(pattern))
    if not files:
        raise ValueError(f"No trials match {directory / pattern}")
    samples = []
    for path in files:
        trial = json.loads(path.read_text())
        values = trial["samples_ms"]
        if not values or len(values) != trial["sent"]:
            raise ValueError(f"{path} must contain one sample per sent probe")
        samples.extend(values)
    return samples


def plot(rows, title, subtitle, output):
    from matplotlib.figure import Figure
    from matplotlib.lines import Line2D

    figure = Figure(figsize=(10.4, 5.1), facecolor="white")
    axis = figure.add_axes((0.235, 0.21, 0.61, 0.50))
    positions = list(range(len(rows) - 1, -1, -1))
    figure.text(0.035, 0.93, title, fontsize=21, weight="bold", color="#142337")
    figure.text(0.035, 0.865, subtitle, fontsize=11, color="#48576a")
    figure.text(0.927, 0.747, "Missed", ha="center", weight="bold", color="#22314a")
    figure.text(0.035, 0.055, "Percentiles use replies received within the reply deadline.",
                fontsize=9, color="#48576a")
    axis.set(ylim=(-0.6, len(rows) - 0.4), yticks=positions, xlabel="Round-trip time (ms)")
    axis.set_yticklabels([name for name, _ in rows])
    axis.tick_params(axis="y", length=0, pad=8)
    axis.set_axisbelow(True)
    axis.grid(axis="x", color="#e2e8ef")
    axis.spines[["top", "left", "right"]].set_visible(False)
    axis.margins(x=0.17)
    handles = [
        Line2D([], [], marker=shape, color=color, linestyle="none", label=label)
        for _, color, shape, label in PERCENTILES
    ]
    figure.legend(handles=handles, loc="center left", bbox_to_anchor=(0.223, 0.782),
                  ncol=3, frameon=False)

    for position, (_, samples) in zip(positions, rows):
        received = sorted(value for value in samples if value is not None)
        missed = len(samples) - len(received)
        figure_y = figure.transFigure.inverted().transform(axis.transData.transform((0, position)))[1]
        figure.text(0.927, figure_y, f"{missed}/{len(samples)}", ha="center", va="center",
                    color="#a03336" if missed else "#48576a")
        if not received:
            continue
        values = [received[math.ceil(len(received) * p / 100) - 1] for p, *_ in PERCENTILES]
        axis.hlines(position, values[0], values[-1], color="#c4cddd", linewidth=2)
        for value, (_, color, shape, _) in zip(values, PERCENTILES):
            axis.plot(value, position, color=color, marker=shape, markersize=7,
                      markeredgecolor="white", markeredgewidth=0.6)
        axis.annotate(f"{values[-1]:.1f}", (values[-1], position), xytext=(9, 0),
                      textcoords="offset points", va="center", fontsize=10, color="#542993")

    figure.savefig(output, dpi=160)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--local", required=True, type=Path, help="Directory with *-local-*.json files")
    parser.add_argument("--remote", required=True, type=Path, help="Directory with *-clean-*.json files")
    parser.add_argument("--output", required=True, type=Path, help="Directory for the two PNG files")
    args = parser.parse_args()

    try:
        local = [(label, read_samples(args.local, f"{path}-local-*.json"))
                 for path, _, label, _ in PATHS]
        remote = [(label, read_samples(args.remote, f"{path}-clean-*.json"))
                  for _, path, _, label in PATHS]
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))

    args.output.mkdir(parents=True, exist_ok=True)
    plot(local, "ROS 2 topic latency · Local", "Single-machine smoke tests",
         args.output / "latency-local.png")
    plot(remote, "ROS 2 topic latency · Remote clean", "Two-machine trials · No added impairment",
         args.output / "latency-remote-clean.png")


if __name__ == "__main__":
    main()
