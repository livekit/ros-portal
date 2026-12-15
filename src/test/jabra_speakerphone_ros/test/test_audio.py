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

import numpy as np

from jabra_speakerphone_ros.audio import convert, OpusDecoder, PlaybackBuffer, tone


def pcm(samples):
    return np.asarray(samples, dtype='<i2').tobytes()


def test_convert_mono_to_stereo_same_rate():
    out = convert(pcm([1, -2, 3]), 1, 48000, 2, 48000)
    assert out.tolist() == [[1, 1], [-2, -2], [3, 3]]


def test_convert_stereo_to_mono_averages():
    out = convert(pcm([10, 20, -10, -30]), 2, 16000, 1, 16000)
    assert out.tolist() == [[15], [-20]]


def test_convert_resamples_length():
    out = convert(pcm(np.zeros(160)), 1, 16000, 2, 48000)  # 10 ms
    assert out.shape == (480, 2)
    assert out.dtype == np.int16


def test_convert_drops_partial_frame():
    assert convert(pcm([1, 2, 3]), 2, 8000, 2, 8000).tolist() == [[1, 2]]


def test_playback_buffer_pads_and_caps():
    buf = PlaybackBuffer(channels=1, rate=1000)  # Cap is 200 samples.
    buf.push(np.arange(300, dtype=np.int16).reshape(-1, 1))
    assert buf.pull(1).tolist() == [[100]]  # Oldest 100 samples dropped.
    rest = buf.pull(250)
    assert rest[198:].ravel().tolist() == [299] + [0] * 51


def test_tone_is_on_one_channel_only():
    right = tone(1, channels=2, rate=8000, seconds=0.1)
    assert right.shape == (800, 2)
    assert not right[:, 0].any()
    assert np.abs(right[:, 1]).max() > 9000


def test_opus_decoder_decodes_silence_frame():
    dec = OpusDecoder()
    # A 20 ms fullband CELT silence packet.
    pcm = dec.decode(bytes([0xF8, 0xFF, 0xFE]))
    assert len(pcm) == 960 * OpusDecoder.CHANNELS * 2
