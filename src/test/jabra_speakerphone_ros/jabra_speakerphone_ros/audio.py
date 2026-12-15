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

"""Device selection and PCM conversion, ported from the standalone speakerphone scripts."""

import ctypes
import ctypes.util
from dataclasses import dataclass
import logging
import threading
from typing import Optional

import numpy as np
import sounddevice as sd

# Start at 48 kHz: the Jabra Speak 510 lists 16 kHz playback but plays it about 3x too fast.
PREFERRED_RATES = (48000, 44100, 32000, 24000, 16000, 8000)
MAX_CHANNELS = 2
MAX_BUFFER_MS = 200  # Playback older than this is dropped to bound latency.

log = logging.getLogger(__name__)


@dataclass
class DeviceConfig:
    index: int
    name: str
    channels: int
    rate: int

    def __str__(self) -> str:
        return f'[{self.index}] {self.name}  {self.channels} ch @ {self.rate} Hz'


def _has(dev: dict, kind: str) -> bool:
    return dev[f'max_{kind}_channels'] > 0


def _find(name: Optional[str], kind: str) -> int:
    """Return the first device matching name, else the first USB duplex device, else the default."""
    for idx, dev in enumerate(sd.query_devices()):
        lowered = dev['name'].lower()
        if name and name.lower() in lowered and _has(dev, kind):
            return idx
        if not name and 'usb' in lowered and _has(dev, 'input') and _has(dev, 'output'):
            return idx
    if name:
        raise RuntimeError(
            f'No {kind} device matching {name!r}. PulseAudio may hold it for a few seconds '
            'after it plays sound; try again.')
    default = sd.default.device[0 if kind == 'input' else 1]
    if default is None or default < 0:
        raise RuntimeError(f'No {kind} device found.')
    log.warning('No USB speakerphone found. Using the system default %s device.', kind)
    return default


def _config(index: int, kind: str) -> DeviceConfig:
    dev = sd.query_devices(index)
    channels = min(MAX_CHANNELS, dev[f'max_{kind}_channels'])
    check = sd.check_input_settings if kind == 'input' else sd.check_output_settings
    for rate in PREFERRED_RATES:
        try:
            check(device=index, channels=channels, samplerate=rate, dtype='int16')
            return DeviceConfig(index, dev['name'], channels, rate)
        except Exception:
            continue
    return DeviceConfig(index, dev['name'], channels, int(dev['default_samplerate']))


def resolve_devices(name: Optional[str] = None) -> tuple[DeviceConfig, DeviceConfig]:
    """Return (mic, speaker) configs for the device whose name contains name, or auto-detect."""
    return _config(_find(name, 'input'), 'input'), _config(_find(name, 'output'), 'output')


def convert(data: bytes, channels: int, rate: int, out_channels: int, out_rate: int) -> np.ndarray:
    """Convert interleaved s16le PCM to int16 samples shaped (n, out_channels) at out_rate."""
    x = np.frombuffer(data, dtype='<i2')[: len(data) // 2 // channels * channels]
    x = x.reshape(-1, channels)
    if channels != out_channels:
        x = x.mean(axis=1, keepdims=True) if out_channels == 1 else x[:, :1]
        x = np.repeat(x, out_channels, axis=1)
    if rate != out_rate and len(x):
        # shortcut: per-message linear resampling, fine for speech; use a polyphase filter for music.
        n = round(len(x) * out_rate / rate)
        pos = np.linspace(0, len(x) - 1, n)
        x = np.stack([np.interp(pos, np.arange(len(x)), x[:, c]) for c in range(out_channels)], 1)
    return x.astype(np.int16)


class PlaybackBuffer:
    """Thread-safe FIFO of int16 samples shaped (n, channels), capped at MAX_BUFFER_MS."""

    def __init__(self, channels: int, rate: int):
        self.channels = channels
        self._buf = np.empty((0, channels), dtype=np.int16)
        self._lock = threading.Lock()
        self._max = rate * MAX_BUFFER_MS // 1000

    def push(self, samples: np.ndarray) -> None:
        with self._lock:
            self._buf = np.concatenate((self._buf, samples))[-self._max:]

    def pull(self, n: int) -> np.ndarray:
        with self._lock:
            out, self._buf = self._buf[:n], self._buf[n:]
        if len(out) < n:  # Underrun: pad with silence.
            out = np.concatenate((out, np.zeros((n - len(out), self.channels), np.int16)))
        return out


def tone(channel: int, channels: int, rate: int, seconds: float = 1.0, hz: float = 440) -> np.ndarray:
    """Return int16 samples shaped (n, channels) with a faded sine on one channel only."""
    t = np.arange(int(rate * seconds)) / rate
    x = 0.3 * np.sin(2 * np.pi * hz * t) * np.minimum(1, np.minimum(t, t[::-1]) / 0.02)
    out = np.zeros((len(t), channels), dtype=np.int16)
    out[:, channel] = (x * 32767).astype(np.int16)
    return out


class OpusDecoder:
    """Decode raw Opus packets to interleaved s16le PCM (RATE Hz, CHANNELS ch) with libopus."""

    RATE = 48000
    CHANNELS = 2
    MAX_FRAMES = 5760  # 120 ms at 48 kHz, the longest Opus packet.
    _lib = None

    def __init__(self):
        if OpusDecoder._lib is None:
            path = ctypes.util.find_library('opus')
            if not path:
                raise RuntimeError('libopus not found (apt install libopus0)')
            lib = ctypes.CDLL(path)
            lib.opus_decoder_create.restype = ctypes.c_void_p
            lib.opus_decoder_create.argtypes = [
                ctypes.c_int32, ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
            lib.opus_decode.argtypes = [
                ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int32,
                ctypes.POINTER(ctypes.c_int16), ctypes.c_int, ctypes.c_int]
            lib.opus_decoder_destroy.argtypes = [ctypes.c_void_p]
            OpusDecoder._lib = lib
        err = ctypes.c_int()
        self._dec = self._lib.opus_decoder_create(self.RATE, self.CHANNELS, ctypes.byref(err))
        if err.value or not self._dec:
            raise RuntimeError(f'opus_decoder_create failed: {err.value}')
        self._pcm = (ctypes.c_int16 * (self.MAX_FRAMES * self.CHANNELS))()

    def decode(self, packet: bytes) -> bytes:
        """Return the PCM for one packet, or b'' if it cannot be decoded."""
        n = self._lib.opus_decode(self._dec, packet, len(packet), self._pcm, self.MAX_FRAMES, 0)
        return bytes(memoryview(self._pcm).cast('B')[:max(n, 0) * self.CHANNELS * 2])

    def __del__(self):
        if getattr(self, '_dec', None):
            self._lib.opus_decoder_destroy(self._dec)
