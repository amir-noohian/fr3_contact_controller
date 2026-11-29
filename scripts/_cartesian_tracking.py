#!/usr/bin/env python3
"""Display desired and measured compression from a Cartesian force ROS 2 bag."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from rosbags.highlevel import AnyReader, AnyReaderError
from rosbags.typesys import Stores, get_typestore

MESSAGE_TYPE = "std_msgs/msg/Float64MultiArray"
BASE_WRENCH_TOPIC = "/franka_robot_state_broadcaster/external_wrench_in_base_frame"
WRENCH_TYPE = "geometry_msgs/msg/WrenchStamped"
TARE_SECONDS = 0.25
PHASE_NAMES = (
    "Taring", "Seeking contact", "Regulating", "Complete", "Invalid state",
    "Force limit", "Workspace limit", "Joint limit", "Jacobian limit",
    "No contact", "Contact lost", "Speed limit",
    "Settling", "Settling timed out", "Tare timed out", "X tracking limit", "X speed limit",
    "IAC1 angle limit", "IAC1 motion acceleration limit", "IAC1 task wrench limit",
)
TERMINAL_PHASES = (*range(3, 12), *range(13, len(PHASE_NAMES)))


def read_tracking(bag, topic):
    timestamps = []
    samples = []
    wrench_timestamps = []
    wrench_samples = []
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as reader:
        connections = [item for item in reader.connections if item.topic == topic]
        if not connections:
            raise ValueError(f"Topic {topic!r} is missing from the bag.")
        if any(item.msgtype != MESSAGE_TYPE for item in connections):
            raise ValueError(f"Expected {MESSAGE_TYPE} on {topic!r}.")
        connections += [
            item for item in reader.connections
            if item.topic == BASE_WRENCH_TOPIC and item.msgtype == WRENCH_TYPE
        ]

        for connection, timestamp, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            if connection.msgtype == WRENCH_TYPE:
                force = message.wrench.force
                if np.isfinite([force.x, force.z]).all():
                    wrench_timestamps.append(timestamp)
                    # Match the controller's environment-on-tool sign.
                    wrench_samples.append((-force.x, -force.z))
                continue
            if len(message.data) not in (15, 16, 17, 21, 28, 32):
                raise ValueError("Unexpected Cartesian controller telemetry layout.")
            target, reference, measured, phase = message.data[[1, 2, 3, 7]]
            if phase not in range(len(PHASE_NAMES)):
                raise ValueError(f"Unknown force tracking phase {phase}.")
            timestamps.append(timestamp)
            vertical_speed = message.data[15] if len(message.data) >= 16 else np.nan
            speed_guard = message.data[16] if len(message.data) >= 17 else 0.02
            reference_x = message.data[17] if len(message.data) >= 21 else np.nan
            reference_z, effective_angle, nominal_angle = (
                message.data[[21, 24, 27]] if len(message.data) >= 28 else (np.nan,) * 3
            )
            friction_feedforward = friction_residual = np.nan
            if len(message.data) == 32:
                # Project the logged feedforward onto base X and use the same-cycle force sample.
                friction_feedforward = message.data[30] * np.cos(message.data[31])
                if phase == 2:
                    friction_residual = message.data[28] + friction_feedforward
            samples.append((
                target, reference, measured, int(phase), vertical_speed, speed_guard,
                message.data[5], reference_x, message.data[6], reference_z,
                effective_angle, nominal_angle, friction_feedforward, friction_residual,
            ))

    if not samples:
        raise ValueError(f"The bag has no samples on {topic!r}.")

    elapsed = (np.asarray(timestamps, dtype=np.int64) - timestamps[0]) * 1e-9
    columns = np.asarray(samples).T
    phase = columns[3].astype(int)
    # The controller republishes its terminal status until deactivated.
    # Keep the first stop sample without letting repeated samples stretch the plot.
    stop = len(phase)
    while stop > 1 and phase[stop - 1] in TERMINAL_PHASES and phase[stop - 1] == phase[stop - 2]:
        stop -= 1
    trimmed = columns[:, :stop]
    wrench = None
    if wrench_samples:
        wrench_elapsed = (np.asarray(wrench_timestamps, dtype=np.int64) - timestamps[0]) * 1e-9
        wrench = align_force_components(wrench_elapsed, np.asarray(wrench_samples),
                                        elapsed[:stop], phase[:stop])
    return elapsed[:stop], *trimmed[:3], phase[:stop], *trimmed[4:-2], wrench, *trimmed[-2:]


def align_force_components(wrench_time, force, elapsed, phase):
    """Align the wrench to tracking time and estimate the tare between phase samples."""
    tared = False
    first_active = np.flatnonzero(phase != 0)
    if len(first_active):
        index = first_active[0]
        if index > 0 and phase[index] in (1, 2):
            tare_end = (elapsed[index - 1] + elapsed[index]) / 2
            tare_start = tare_end - TARE_SECONDS
            tare_window = (wrench_time >= tare_start) & (wrench_time < tare_end)
            if wrench_time[0] <= tare_start and tare_window.any():
                force = force - force[tare_window].mean(axis=0)
                tared = True

    in_run = (wrench_time >= elapsed[0]) & (wrench_time <= elapsed[-1])
    if in_run.any():
        return wrench_time[in_run], force[in_run], tared
    return None


def plot_tracking(elapsed, target, reference, measured, phase, vertical_speed, speed_guard,
                  x, reference_x, z, reference_z, effective_angle, nominal_angle,
                  wrench=None, friction_feedforward=None, friction_residual=None, *, output=None):
    has_speed = np.isfinite(vertical_speed).any()
    has_x = np.isfinite(reference_x).any()
    has_iac1 = np.isfinite(nominal_angle).any()
    has_friction = friction_feedforward is not None and np.isfinite(friction_feedforward).any()
    has_residual = friction_residual is not None and np.isfinite(friction_residual).any()
    panel_count = 1 + int(has_speed) + int(has_x) + 2 * int(has_iac1) + int(has_friction)
    panel_count += int(has_residual)
    if wrench is not None:
        panel_count += 2
    figure, axes = plt.subplots(
        panel_count, 1, sharex=True, squeeze=False,
        figsize=(10, 5 + 2 * (panel_count - 1)), layout="constrained",
    )
    panels = iter(axes[:, 0])
    ax = next(panels)
    taring = phase == 0
    force_run = (phase == 1) | (phase == 2)
    running = force_run | (phase == 12)
    ax.plot(elapsed, target, ":", color="0.4", label="Configured target")
    ax.plot(elapsed, np.where(force_run, reference, np.nan), "--", label="Force reference")
    marker = "o" if running.sum() < 10 else None
    if has_friction:
        force_label = "Measured force feedback"
    else:
        force_label = "Measured X/Z force magnitude" if has_iac1 else "Measured compression"
    ax.plot(elapsed, np.where(running, measured, np.nan), marker=marker, label=force_label)
    if taring.any():
        ax.plot(elapsed, np.where(taring, measured, np.nan), ":", label="Uncorrected force during tare")

    stopped = np.isin(phase, TERMINAL_PHASES)
    terminal = stopped & np.r_[True, ~stopped[:-1]]
    for stamp, status in zip(elapsed[terminal], phase[terminal]):
        ax.axvline(stamp, color="0.5", linewidth=1)
        ax.annotate(
            PHASE_NAMES[status], (stamp, 1), xycoords=("data", "axes fraction"),
            xytext=(-4, -5), textcoords="offset points", ha="right", va="top",
        )

    title = "FR3 Cartesian hybrid tracking" if has_x else "FR3 Cartesian force tracking"
    if has_friction:
        title = "FR3 Cartesian hybrid IAC1 with friction compensation"
    elif has_iac1:
        title = "FR3 Cartesian hybrid IAC1 tracking"
    ax.set(title=title, ylabel="Force (N)")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower right" if has_residual else "best")
    if wrench is not None:
        wrench_time, force, tared = wrench
        force_label = "Tare corrected (estimated)" if tared else "Untared"
        for axis, component, color in zip(("x", "z"), force.T, ("C1", "C2")):
            force_ax = next(panels)
            force_ax.plot(wrench_time, component, color=color, label=force_label)
            force_ax.axhline(0, color="0.5", linewidth=0.8)
            force_ax.set_ylabel(f"Base $F_{axis}$ (N)")
            force_ax.grid(alpha=0.3)
            force_ax.legend(loc="upper right")
    if has_friction:
        friction_ax = next(panels)
        friction_ax.plot(elapsed, friction_feedforward, color="C4")
        friction_ax.axhline(0, color="0.5", linewidth=0.8)
        friction_ax.set_ylabel("X feedforward (N)")
        friction_ax.grid(alpha=0.3)
    if has_residual:
        residual_ax = next(panels)
        residual_ax.plot(elapsed, friction_residual, color="C3",
                         label=r"$F_x + F_{\mathrm{ff},x}$")
        residual_ax.axhline(0, color="0.5", linewidth=0.8)
        residual_ax.set_ylabel("X residual force (N)")
        residual_ax.grid(alpha=0.3)
        residual_ax.legend(loc="upper right")
    if has_speed:
        speed_ax = next(panels)
        speed_ax.plot(elapsed, 1000 * vertical_speed, label="Measured Z velocity")
        speed_ax.plot(elapsed, 1000 * speed_guard, ":", color="0.4", label="Speed guard")
        speed_ax.plot(elapsed, -1000 * speed_guard, ":", color="0.4")
        speed_ax.set_ylabel("Vertical velocity (mm/s)")
        speed_ax.grid(alpha=0.3)
        speed_ax.legend()
    if has_x:
        x_ax = next(panels)
        x_origin = x[0]
        x_ax.plot(elapsed, 1000 * (reference_x - x_origin), "--", label="Reference X")
        x_ax.plot(elapsed, 1000 * (x - x_origin), label="Measured X")
        x_ax.set_ylabel("X displacement (mm)")
        x_ax.grid(alpha=0.3)
        x_ax.legend()
    if has_iac1:
        z_ax = next(panels)
        z_ax.plot(elapsed, 1000 * (reference_z - z[0]), "--", label="Reference Z")
        z_ax.plot(elapsed, 1000 * (z - z[0]), label="Measured Z")
        z_ax.set_ylabel("Z displacement (mm)")
        z_ax.grid(alpha=0.3)
        z_ax.legend()
        angle_ax = next(panels)
        angle_ax.plot(elapsed, np.rad2deg(nominal_angle), ":", label="Nominal angle")
        angle_ax.plot(elapsed, np.rad2deg(effective_angle), label="Effective angle")
        angle_ax.set_ylabel("Surface angle (°)")
        angle_ax.grid(alpha=0.3)
        angle_ax.legend()
    axes[-1, 0].set_xlabel("Time since first sample (s)")
    if output is None:
        plt.show()
    else:
        figure.savefig(output, dpi=160)
        plt.close(figure)


def main(default_topic, description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("bag", type=Path, help="ROS 2 bag directory containing metadata.yaml")
    parser.add_argument("--topic", default=default_topic, help="Tracking topic to read")
    parser.add_argument("--output", type=Path, help="Save the plot to a file")
    args = parser.parse_args()
    try:
        plot_tracking(*read_tracking(args.bag, args.topic), output=args.output)
    except (AnyReaderError, OSError, ValueError) as error:
        parser.exit(1, f"Could not plot force tracking data: {error}\n")
