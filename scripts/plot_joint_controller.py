#!/usr/bin/env python3
"""Plot joint tracking from a ROS 2 bag using rosbags and matplotlib."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from rosbags.highlevel import AnyReader, AnyReaderError
from rosbags.typesys import Stores, get_typestore

DEFAULT_TOPIC = "/joint_controller/joint2_tracking"
LEGACY_TOPIC = "/joint_effort_controller/joint2_tracking"
MESSAGE_TYPE = "control_msgs/msg/JointControllerState"


def read_tracking(bag_path, topic=None):
    samples = []
    with AnyReader([bag_path], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as reader:
        if topic is None:
            topics = {item.topic for item in reader.connections}
            topic = next((name for name in (DEFAULT_TOPIC, LEGACY_TOPIC) if name in topics),
                         DEFAULT_TOPIC)
        connections = [item for item in reader.connections if item.topic == topic]
        if not connections:
            raise ValueError(f"Topic {topic!r} is missing from the bag.")
        if any(item.msgtype != MESSAGE_TYPE for item in connections):
            raise ValueError(f"Expected {MESSAGE_TYPE} on {topic!r}.")

        for connection, recorded_ns, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            stamp = message.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            samples.append((stamp_ns or recorded_ns, message.set_point,
                            message.process_value, message.command))

    if not samples:
        raise ValueError(f"The bag has no samples on {topic!r}.")

    samples.sort(key=lambda sample: sample[0])
    timestamps, reference, measured, effort = zip(*samples)
    elapsed = (np.asarray(timestamps, dtype=np.int64) - timestamps[0]) * 1e-9
    return elapsed, np.rad2deg(reference), np.rad2deg(measured), np.asarray(effort)


def plot_tracking(elapsed, reference, measured, effort, title):
    fig, (position_ax, effort_ax) = plt.subplots(
        2, 1, sharex=True, figsize=(10, 6), layout="constrained"
    )
    fig.suptitle(title)

    position_ax.plot(elapsed, reference, "--", label="Reference", color="tab:orange")
    position_ax.plot(elapsed, measured, label="Measured", color="tab:blue")
    position_ax.set_ylabel("Joint angle (°)")
    position_ax.legend()

    effort_ax.plot(elapsed, effort, color="tab:purple")
    effort_ax.set_ylabel("Commanded effort (Nm)")
    effort_ax.set_xlabel("Time since first sample (s)")

    for axis in (position_ax, effort_ax):
        axis.grid(alpha=0.3)

    plt.show()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="ROS 2 bag directory containing metadata.yaml")
    parser.add_argument("--topic", help="Override the joint tracking topic")
    args = parser.parse_args()

    try:
        elapsed, reference, measured, effort = read_tracking(args.bag, args.topic)
        title = args.topic or "FR3 joint 2 tracking"
        plot_tracking(elapsed, reference, measured, effort, title)
    except (AnyReaderError, OSError, ValueError) as error:
        parser.exit(1, f"Could not plot tracking data: {error}\n")

if __name__ == "__main__":
    main()
