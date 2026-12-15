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
Manual speaker and mic check of speakerphone_node through the ROS graph.

1. Publish a 440 Hz tone for the left channel, then the right, on speaker_topic.
2. Record mic_topic for the given number of seconds and print the levels.
3. Publish the recording on speaker_topic to play it back.
"""

from array import array
import sys
import threading
import time

from foxglove_msgs.msg import RawAudio
from jabra_speakerphone_ros.audio import tone
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

TONE_RATE = 48000
FRAME_MS = 20
LEAD_S = 0.06  # Publish ahead of real time so the node's playback buffer does not run dry.


class AudioCheck(Node):

    def __init__(self):
        super().__init__('speakerphone_audio_check')
        self.seconds = self.declare_parameter('seconds', 5.0).value
        speaker_topic = self.declare_parameter('speaker_topic', '/agent/speech').value
        self.mic_topic = self.declare_parameter('mic_topic', '/audio/microphone').value
        self.publisher = self.create_publisher(RawAudio, speaker_topic, 10)
        self.create_subscription(RawAudio, self.mic_topic, self.on_mic, 10)
        self.mic_format = None  # (rate, channels) of the last mic message.
        self.recording = None  # A list of PCM chunks while recording.

    def on_mic(self, msg: RawAudio):
        self.mic_format = (msg.sample_rate, msg.number_of_channels)
        if self.recording is not None:
            self.recording.append(bytes(msg.data))

    def play(self, samples: np.ndarray, rate: int, settle: bool = True):
        """Publish int16 samples shaped (n, channels) in real time, FRAME_MS per message."""
        step = rate * FRAME_MS // 1000
        start = time.monotonic()
        for i in range(0, len(samples), step):
            time.sleep(max(0.0, start + i / rate - LEAD_S - time.monotonic()))
            msg = RawAudio()
            msg.timestamp = self.get_clock().now().to_msg()
            msg.format = 'pcm-s16'
            msg.sample_rate = rate
            msg.number_of_channels = samples.shape[1]
            msg.data = array('B', samples[i:i + step].tobytes())
            self.publisher.publish(msg)
        if settle:
            time.sleep(LEAD_S + 0.2)  # Let the last messages play out.

    def wait_for_node(self) -> bool:
        """
        Wait for mic audio, then for the node to subscribe to speaker_topic.

        The node only subscribes to audio topics that have publishers, so
        silence is published until it does.
        """
        log = self.get_logger()
        deadline = time.monotonic() + 10.0
        while not self.mic_format:
            if time.monotonic() > deadline:
                if self.count_publishers(self.mic_topic):
                    log.error(f'{self.mic_topic} has a publisher but sends no audio. '
                              'Is the speakerphone plugged in? Check the node log.')
                else:
                    log.error(f'Nothing publishes {self.mic_topic}. '
                              'Is speakerphone_node running (same ROS_DOMAIN_ID)?')
                return False
            time.sleep(0.1)
        silence = np.zeros((TONE_RATE * FRAME_MS // 1000, 2), np.int16)
        deadline = time.monotonic() + 5.0
        while not self.publisher.get_subscription_count():
            if time.monotonic() > deadline:
                log.error('speakerphone_node did not subscribe to the speaker topic.')
                return False
            self.play(silence, TONE_RATE, settle=False)
        return True

    def run(self) -> bool:
        log = self.get_logger()
        if not self.wait_for_node():
            return False

        for channel, side in ((0, 'left'), (1, 'right')):
            log.info(f'Playing a 440 Hz tone on the {side} channel')
            self.play(tone(channel, 2, TONE_RATE), TONE_RATE)

        log.info(f'Recording {self.seconds:.0f} s from the mic, talk now')
        self.recording = []
        time.sleep(self.seconds)
        chunks, self.recording = self.recording, None
        rate, channels = self.mic_format
        x = np.frombuffer(b''.join(chunks), dtype='<i2').reshape(-1, channels)
        if not len(x):
            log.error('No mic audio received.')
            return False
        rms = np.sqrt(np.mean(np.square(x / 32768.0)))
        peak = np.max(np.abs(x)) / 32768.0
        log.info(f'Recorded {len(x) / rate:.1f} s at {rate} Hz, {channels} ch: '
                 f'peak {peak:.3f}, RMS {20 * np.log10(max(rms, 1e-9)):.1f} dBFS')
        if peak < 1e-4:
            log.warn('The mic looks silent. Check the mute button.')

        log.info('Playing the recording back')
        self.play(x, rate)
        log.info('Done')
        return True


def main():
    rclpy.init()
    node = AudioCheck()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        pass
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
