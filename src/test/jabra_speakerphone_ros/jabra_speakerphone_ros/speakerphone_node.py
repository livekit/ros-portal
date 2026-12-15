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

The mic is published on mic_topic while it has subscribers. Any
foxglove_msgs/msg/RawAudio or CompressedAudio (opus) topic that appears on the
graph is subscribed to and played on the speaker. Echo cancellation is left to
the speakerphone.
"""

from array import array
import time

from foxglove_msgs.msg import CompressedAudio, RawAudio
from jabra_speakerphone_ros.audio import convert, OpusDecoder, PlaybackBuffer, resolve_devices
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import sounddevice as sd

FRAME_MS = 20  # ROS Portal accepts at most 100 ms per RawAudio message.
RETRY_S = 2.0  # How often to retry opening a missing or failed device.
SCAN_S = 0.5  # How often to look for new audio topics.
IDLE_S = 5.0  # Drop a speaker subscription after this long with no audio.
AUDIO_TYPES = {
    'foxglove_msgs/msg/RawAudio': RawAudio,
    'foxglove_msgs/msg/CompressedAudio': CompressedAudio,
}


class SpeakerphoneNode(Node):
    """
    Bridge the speakerphone to ROS. The topics always exist, even with no device.

    Mic audio is published only while mic_topic has subscribers. Every SCAN_S
    seconds the graph is scanned for audio topics with publishers; each one is
    subscribed to and played, and dropped after IDLE_S seconds without audio.
    If the device is missing or fails, the node keeps running and retries every
    RETRY_S seconds.
    """

    def __init__(self):
        super().__init__('jabra_speakerphone')
        self.device = self.declare_parameter('device', '').value or None
        self.mic_topic = self.declare_parameter('mic_topic', '/audio/microphone').value
        self.get_logger().info(f'Mic -> {self.mic_topic}; playing any audio topic')

        self.publisher = self.create_publisher(RawAudio, self.mic_topic, 10)
        self.speakers = {}  # topic -> [subscription, last audio time (monotonic)]
        self.opus = {}  # topic -> OpusDecoder
        self.mic = self.spk = self.playback = None
        self.input = self.output = None
        self.closing = False
        self.open_device()
        self.create_timer(RETRY_S, self.check_streams)
        self.create_timer(SCAN_S, self.scan_topics)

    def scan_topics(self):
        """Subscribe to new audio topics with publishers and drop idle ones."""
        now = time.monotonic()
        for topic, (sub, last) in list(self.speakers.items()):
            if now - last > IDLE_S:
                self.destroy_subscription(sub)
                del self.speakers[topic]
                self.opus.pop(topic, None)
                self.get_logger().info(f'Speaker <- {topic} idle, unsubscribed')
        for topic, types in self.get_topic_names_and_types():
            if topic == self.mic_topic or topic in self.speakers:
                continue
            msg_type = next((AUDIO_TYPES[t] for t in types if t in AUDIO_TYPES), None)
            if msg_type is None or not self.count_publishers(topic):
                continue
            sub = self.create_subscription(
                msg_type, topic, lambda msg, t=topic: self.on_audio(t, msg), 10)
            self.speakers[topic] = [sub, now]
            self.get_logger().info(f'Speaker <- {topic} ({msg_type.__name__})')

    def open_device(self):
        """Open the mic and speaker streams. Log and return False on failure."""
        try:
            mic, spk = resolve_devices(self.device)
            playback = PlaybackBuffer(spk.channels, spk.rate)
            output = sd.OutputStream(
                device=spk.index, samplerate=spk.rate, channels=spk.channels,
                dtype='int16', blocksize=spk.rate * FRAME_MS // 1000, latency='low',
                callback=self.on_speaker)
            self.mic, self.spk, self.playback, self.output = mic, spk, playback, output
            self.input = sd.InputStream(
                device=mic.index, samplerate=mic.rate, channels=mic.channels,
                dtype='int16', blocksize=mic.rate * FRAME_MS // 1000, latency='low',
                callback=self.on_mic)
            self.output.start()
            self.input.start()
        except Exception as e:  # noqa: BLE001 - any device error must not kill the node.
            self.close_streams()
            self.get_logger().warn(
                f'Speakerphone not available, retrying every {RETRY_S:g} s: {e}',
                throttle_duration_sec=30.0)
            return False
        self.get_logger().info(f'mic:     {self.mic}')
        self.get_logger().info(f'speaker: {self.spk}')
        return True

    def check_streams(self):
        """Reopen the device if a stream is missing or stopped (for example, unplugged)."""
        if self.input and self.output and self.input.active and self.output.active:
            return
        if self.input or self.output:
            self.get_logger().warn('Speakerphone stream stopped. Reopening.')
            self.close_streams()
            sd._terminate()  # Refresh PortAudio's device list so a replugged device is found.
            sd._initialize()
        self.open_device()

    def on_mic(self, indata, _frames, _time, _status):
        if self.closing or not self.publisher.get_subscription_count():
            return
        msg = RawAudio()
        msg.timestamp = self.get_clock().now().to_msg()
        msg.format = 'pcm-s16'
        msg.sample_rate = self.mic.rate
        msg.number_of_channels = self.mic.channels
        msg.data = array('B', indata.tobytes())  # Skips rclpy's per-byte check.
        try:
            self.publisher.publish(msg)
        except Exception:  # noqa: BLE001 - context may be shutting down.
            pass

    def on_speaker(self, outdata, frames, _time, _status):
        outdata[:] = self.playback.pull(frames)

    def on_audio(self, topic: str, msg):
        self.speakers[topic][1] = time.monotonic()
        if isinstance(msg, CompressedAudio):
            if msg.format != 'opus':
                self.drop(topic, f'format={msg.format!r}')
                return
            decoder = self.opus.get(topic)
            if decoder is None:
                decoder = self.opus[topic] = OpusDecoder()
            data, channels, rate = decoder.decode(bytes(msg.data)), decoder.CHANNELS, decoder.RATE
        elif msg.format != 'pcm-s16' or not msg.sample_rate or not msg.number_of_channels:
            self.drop(topic, f'format={msg.format!r} rate={msg.sample_rate} '
                             f'channels={msg.number_of_channels}')
            return
        else:
            data, channels, rate = bytes(msg.data), msg.number_of_channels, msg.sample_rate
        if self.playback is None:
            return  # No device yet: drop the audio.
        self.playback.push(convert(data, channels, rate, self.spk.channels, self.spk.rate))

    def drop(self, topic: str, why: str):
        self.get_logger().warn(f'Dropping unsupported audio on {topic}: {why}',
                               throttle_duration_sec=5.0)

    def close_streams(self):
        for stream in (self.input, self.output):
            if stream is None:
                continue
            try:
                stream.abort()
                stream.close()
            except Exception:  # noqa: BLE001 - the device may already be gone.
                pass
        self.input = self.output = None

    def close(self):
        self.closing = True
        self.close_streams()


def main():
    rclpy.init()
    node = SpeakerphoneNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
