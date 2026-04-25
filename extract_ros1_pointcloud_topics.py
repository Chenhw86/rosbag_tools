#!/usr/bin/env python3
import argparse
import os
import time
from typing import Dict, Iterable, List, Tuple

import rosbag
from sensor_msgs import point_cloud2


TARGET_TOPICS = [
    "/end_target_point",
    "/fusion_map",
    "/start_target_point",
    "/convert_map"
]


def topic_to_dirname(topic: str) -> str:
    return topic.strip("/").replace("/", "_")


def ensure_dir(path: str) -> None:
    os.makedirs(path, exist_ok=True)


def write_ascii_ply(file_path: str, points: Iterable[Tuple[float, float, float]]) -> int:
    point_list: List[Tuple[float, float, float]] = list(points)
    count = len(point_list)
    with open(file_path, "w", encoding="utf-8") as f:
        f.write("ply\n")
        f.write("format ascii 1.0\n")
        f.write(f"element vertex {count}\n")
        f.write("property float x\n")
        f.write("property float y\n")
        f.write("property float z\n")
        f.write("end_header\n")
        for x, y, z in point_list:
            f.write(f"{x:.6f} {y:.6f} {z:.6f}\n")
    return count


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Extract PointCloud2 messages from ROS1 bag topics and save as PLY files."
    )
    parser.add_argument(
        "--bag",
        default="/home/chenhw/xg_slam/4.19上午数据采集/0419_2.bag",
        help="Path to ROS1 .bag file.",
    )
    parser.add_argument(
        "--out",
        default="/home/chenhw/xg_slam/4.19上午数据采集/0419_2_extracted_ply",
        help="Output directory root.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    bag_path = args.bag
    out_root = args.out

    if not os.path.isfile(bag_path):
        raise FileNotFoundError(f"Bag file not found: {bag_path}")

    ensure_dir(out_root)
    counters: Dict[str, int] = {topic: 0 for topic in TARGET_TOPICS}
    total_points: Dict[str, int] = {topic: 0 for topic in TARGET_TOPICS}

    start = time.time()
    print(f"[INFO] Reading bag: {bag_path}")
    print(f"[INFO] Output root: {out_root}")
    print(f"[INFO] Topics: {', '.join(TARGET_TOPICS)}")

    with rosbag.Bag(bag_path, "r") as bag:
        for topic, msg, _ in bag.read_messages(topics=TARGET_TOPICS):
            frame_index = counters[topic]
            counters[topic] += 1

            timestamp = f"{msg.header.stamp.to_sec():.6f}"
            topic_dir = os.path.join(out_root, topic_to_dirname(topic))
            ensure_dir(topic_dir)
            file_name = f"{topic_to_dirname(topic)}_{frame_index:06d}_{timestamp}.ply"
            file_path = os.path.join(topic_dir, file_name)

            points = point_cloud2.read_points(
                msg, field_names=("x", "y", "z"), skip_nans=True
            )
            point_count = write_ascii_ply(file_path, points)
            total_points[topic] += point_count

            print(f"[OK] {topic} -> {file_path} ({point_count} points)")

    elapsed = time.time() - start
    print("\n[SUMMARY]")
    for topic in TARGET_TOPICS:
        print(
            f"  {topic}: {counters[topic]} frames, {total_points[topic]} total points"
        )
    print(f"  elapsed: {elapsed:.2f}s")


if __name__ == "__main__":
    main()
