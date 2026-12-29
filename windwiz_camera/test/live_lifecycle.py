# SPDX-License-Identifier: Apache-2.0

"""Opt-in live check for a ROM-calibrated stereo + IMU camera, without image files."""

from collections import Counter
import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu


def main():
    package = 'windwiz_camera'
    binary = 'windwiz_camera_lifecycle_node' + ('.exe' if os.name == 'nt' else '')
    path = Path(get_package_prefix(package)) / 'lib' / package / binary
    name = f'windwiz_check_{os.getpid()}'
    prefix = f'/{name}/'
    rclpy.init()
    node = rclpy.create_node(name + '_client')
    client = node.create_client(ChangeState, prefix + 'change_state')
    counts = Counter()

    def transition(code):
        request = ChangeState.Request()
        request.transition.id = code
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        if not future.done() or not future.result().success:
            raise RuntimeError(f'Lifecycle transition {code} failed')

    def receive(topic, message):
        if isinstance(message, CameraInfo):
            if not (message.k[0] > 0 and message.k[4] > 0):
                raise ValueError('Invalid camera intrinsics')
        elif isinstance(message, Image):
            if not message.width or not message.height or len(message.data) != message.height * message.step:
                raise ValueError(f'Invalid image on {topic}')
        counts[topic] += 1

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

    topics = {
        'left/image_raw': Image,
        'right/image_raw': Image,
        'left/image_raw/camera_info': CameraInfo,
        'imu': Imu,
        'depth/image_rect_raw': Image,
    }
    for topic, msg_type in topics.items():
        node.create_subscription(msg_type, prefix + topic,
                                 lambda msg, key=topic: receive(key, msg), qos_profile_sensor_data)

    command = [str(path), '--ros-args', '-r', '__node:=' + name, '-p', 'enable_color:=false',
               '-p', 'depth_module.left_profile:=640x400x25']
    process = subprocess.Popen(command)
    try:
        if not client.wait_for_service(timeout_sec=12):
            raise RuntimeError('Lifecycle service unavailable')
        for cycle in range(2):
            transition(Transition.TRANSITION_CONFIGURE)
            counts.clear()
            transition(Transition.TRANSITION_ACTIVATE)
            spin(6)
            transition(Transition.TRANSITION_DEACTIVATE)
            print(f'Cycle {cycle + 1}: {dict(counts)}', flush=True)
            if any(counts[key] < 2 for key in topics):
                raise RuntimeError('Missing camera data')
            spin(0.5)  # Drain messages already in transit.
            before = counts.copy()
            spin(0.5)
            if counts != before:
                raise RuntimeError('Camera still publishing while inactive')
            transition(Transition.TRANSITION_CLEANUP)
        transition(Transition.TRANSITION_UNCONFIGURED_SHUTDOWN)
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
