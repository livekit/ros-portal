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
Bridge a USB speakerphone to foxglove_msgs/msg/RawAudio topics.

The mic is published on mic_topic. Audio received on speaker_topic is played
on the speaker. Echo cancellation is left to the speakerphone.
"""

from array import array

from foxglove_msgs.msg import RawAudio
from jabra_speakerphone_ros.audio import convert, PlaybackBuffer, resolve_devices
import rclpy
from rclpy.node import Node
import sounddevice as sd

FRAME_MS = 20  # ROS Portal accepts at most 100 ms per RawAudio message.


class SpeakerphoneNode(Node):

    def __init__(self):
        super().__init__('jabra_speakerphone')
        device = self.declare_parameter('device', '').value
        mic_topic = self.declare_parameter('mic_topic', '/audio/microphone').value
        speaker_topic = self.declare_parameter('speaker_topic', '/agent/speech').value

        self.mic, self.spk = resolve_devices(device or None)
        self.get_logger().info(f'mic:     {self.mic} -> {mic_topic}')
        self.get_logger().info(f'speaker: {self.spk} <- {speaker_topic}')

        self.publisher = self.create_publisher(RawAudio, mic_topic, 10)
        self.create_subscription(RawAudio, speaker_topic, self.on_audio, 10)
        self.playback = PlaybackBuffer(self.spk.channels, self.spk.rate)

        self.output = sd.OutputStream(
            device=self.spk.index, samplerate=self.spk.rate, channels=self.spk.channels,
            dtype='int16', blocksize=self.spk.rate * FRAME_MS // 1000, latency='low',
            callback=self.on_speaker)
        self.input = sd.InputStream(
            device=self.mic.index, samplerate=self.mic.rate, channels=self.mic.channels,
            dtype='int16', blocksize=self.mic.rate * FRAME_MS // 1000, latency='low',
            callback=self.on_mic)
        self.output.start()
        self.input.start()

    def on_mic(self, indata, _frames, _time, _status):
        msg = RawAudio()
        msg.timestamp = self.get_clock().now().to_msg()
        msg.format = 'pcm-s16'
        msg.sample_rate = self.mic.rate
        msg.number_of_channels = self.mic.channels
        msg.data = array('B', indata.tobytes())  # Skips rclpy's per-byte check.
        self.publisher.publish(msg)

    def on_speaker(self, outdata, frames, _time, _status):
        outdata[:] = self.playback.pull(frames)

    def on_audio(self, msg: RawAudio):
        if msg.format != 'pcm-s16' or not msg.sample_rate or not msg.number_of_channels:
            self.get_logger().warn(
                f'Dropping unsupported RawAudio: format={msg.format!r} '
                f'rate={msg.sample_rate} channels={msg.number_of_channels}',
                throttle_duration_sec=5.0)
            return
        self.playback.push(convert(
            bytes(msg.data), msg.number_of_channels, msg.sample_rate,
            self.spk.channels, self.spk.rate))

    def close(self):
        for stream in (self.input, self.output):
            stream.stop()
            stream.close()


def main():
    rclpy.init()
    node = SpeakerphoneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
