"""Replay only /odom from the default launch and compare fresh ROS commands."""

import argparse
import math
import signal
import sqlite3
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message


def pair(msg):
    return (msg.linear.x, msg.angular.z)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "bag", type=Path, help="SQLite3 bag from default track.launch.py"
    )
    parser.add_argument("--rate", type=float, default=1.0)
    args = parser.parse_args()
    (db,) = args.bag.glob("*.db3")
    with sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True) as conn:
        records = conn.execute(
            "SELECT data FROM messages JOIN topics ON topic_id=topics.id "
            "WHERE name='/cmd_vel' ORDER BY messages.id"
        )
        expected = [pair(deserialize_message(blob, Twist)) for (blob,) in records]
    if not expected:
        raise ValueError("No recorded commands")
    rclpy.init()
    node = rclpy.create_node("replay_check")
    received = []
    node.create_subscription(
        Twist, "/cmd_vel", lambda m: received.append(pair(m)), 1000
    )
    if node.count_publishers("/cmd_vel") or node.count_publishers("/odom"):
        raise RuntimeError("Use an isolated ROS_DOMAIN_ID")
    tracker = subprocess.Popen(
        ["ros2", "run", "drive_lab", "path_tracker"], start_new_session=True
    )
    player = None
    try:
        until = time.monotonic() + 10
        while not node.count_publishers("/cmd_vel"):
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() > until:
                raise RuntimeError("No tracker discovered")
        player = subprocess.Popen(
            [
                "ros2",
                "bag",
                "play",
                str(args.bag),
                "--topics",
                "/odom",
                "--delay",
                "2",
                "--rate",
                str(args.rate),
            ],
            start_new_session=True,
        )
        while player.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
        until = time.monotonic() + 1
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        if player.returncode or len(received) != len(expected):
            raise RuntimeError(
                f"Got {len(received)} commands, expected {len(expected)}"
            )
        error = max(math.dist(a, b) for a, b in zip(expected, received))
        if not error <= 1e-6:
            raise ValueError(f"Replay mismatch: {error}")
        print(f"Verified {len(received)} commands. Max pair difference = {error:.3g}")
    finally:
        import os

        for process in (player, tracker):
            if process and process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
