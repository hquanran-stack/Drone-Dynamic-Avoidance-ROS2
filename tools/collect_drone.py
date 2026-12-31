"""Record front camera frames for offline detector training, one directory per flight."""

import sys
from pathlib import Path

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image


def main():
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node("collect_drone")

    def save(msg):
        assert msg.encoding == "rgb8"
        frame = np.ndarray(
            (msg.height, msg.width, 3), np.uint8, msg.data, strides=(msg.step, 3, 1)
        )
        stamp = msg.header.stamp
        if not cv2.imwrite(
            str(dest / f"{stamp.sec:06d}_{stamp.nanosec:09d}.png"), frame[:, :, ::-1]
        ):
            raise OSError("Could not write camera image")

    node.create_subscription(Image, "/camera/image", save, 5)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
