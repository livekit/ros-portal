#!/usr/bin/env python3

# Copyright 2026 LiveKit
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Publish 16 kHz mono s16le PCM from a FIFO as foxglove_msgs/msg/RawAudio.

ffmpeg on the macOS host fills the FIFO. See the test_utilities README.
"""

from array import array

from foxglove_msgs.msg import RawAudio
import rclpy
from rclpy.node import Node

SAMPLE_RATE = 16000  # Must match `-ar` in the ffmpeg command.
CHUNK_BYTES = SAMPLE_RATE // 50 * 2  # 20 ms of int16 samples.


def main():
    rclpy.init()
    node = Node('microphone_publisher')
    path = node.declare_parameter('pcm_path', '/tmp/mic.pcm').value
    topic = node.declare_parameter('topic', '/audio/microphone').value
    publisher = node.create_publisher(RawAudio, topic, 10)
    node.get_logger().info(f'Publishing audio from {path} on {topic}')
    try:
        with open(path, 'rb') as pcm:
            while rclpy.ok():
                data = pcm.read(CHUNK_BYTES)
                if len(data) < CHUNK_BYTES:
                    break  # The writer closed the FIFO.
                msg = RawAudio()
                msg.timestamp = node.get_clock().now().to_msg()
                msg.format = 'pcm-s16'
                msg.sample_rate = SAMPLE_RATE
                msg.number_of_channels = 1
                msg.data = array('B', data)  # Skips rclpy's per-byte check.
                publisher.publish(msg)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
