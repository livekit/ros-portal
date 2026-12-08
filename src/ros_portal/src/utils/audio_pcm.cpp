/*
 * Copyright 2026 LiveKit
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "ros_portal/utils/audio_pcm.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>

namespace ros_portal::utils {

namespace {
std::int16_t decodePcm16Sample(const std::uint8_t* bytes) {
  const int value = bytes[0] + (static_cast<int>(bytes[1]) << 8);
  return static_cast<std::int16_t>(value < 32768 ? value : value - 65536);
}
} // namespace

bool isSupportedAudioRate(int rate) { return rate >= kMinAudioRate && rate <= kMaxAudioRate && rate % 100 == 0; }

bool readPcm16(const std::vector<std::uint8_t>& bytes, std::vector<std::int16_t>& samples) {
  const auto count = pcmS16LeSampleCount(1, bytes.size());
  if (count == 0) {
    return false;
  }
  samples.resize(count);
  decodePcmS16Le(bytes.data(), 1, samples.data(), count);
  return true;
}

std::size_t pcmS16LeSampleCount(int channels, std::size_t byte_count) {
  if (channels <= 0 || channels > kMaxAudioChannels) {
    return 0;
  }
  const auto frame_bytes = static_cast<std::size_t>(channels) * 2U;
  return byte_count % frame_bytes == 0 ? byte_count / frame_bytes : 0;
}

void decodePcmS16Le(const std::uint8_t* bytes, int channels, std::int16_t* samples, std::size_t sample_count) {
  if (channels == 1) {
    const std::uint16_t one = 1;
    if (*reinterpret_cast<const unsigned char*>(&one) == 1) {
      std::memcpy(samples, bytes, sample_count * sizeof(*samples));
    } else {
      for (std::size_t i = 0; i < sample_count; ++i) {
        samples[i] = decodePcm16Sample(bytes + i * 2U);
      }
    }
    return;
  }
  for (std::size_t i = 0; i < sample_count; ++i) {
    int sum = 0;
    for (int channel = 0; channel < channels; ++channel, bytes += 2U) {
      sum += decodePcm16Sample(bytes);
    }
    samples[i] = static_cast<std::int16_t>(sum / channels);
  }
}

bool readPcmMono(std::string_view format, int channels, const std::vector<std::uint8_t>& bytes,
                 std::vector<std::int16_t>& samples) {
  if (format == "S16LE") {
    const auto count = pcmS16LeSampleCount(channels, bytes.size());
    if (count == 0) {
      return false;
    }
    samples.resize(count);
    decodePcmS16Le(bytes.data(), channels, samples.data(), count);
    return true;
  }
  // Each decoder returns the sample scaled to the signed 16-bit range.
  using Decode = int (*)(const std::uint8_t*);
  struct Format {
    std::string_view name;
    std::size_t width;
    Decode decode;
  };
  static constexpr Format kFormats[] = {
      {"S8", 1U, [](const std::uint8_t* p) { return static_cast<int>(static_cast<std::int8_t>(p[0])) * 256; }},
      {"U8", 1U, [](const std::uint8_t* p) { return (static_cast<int>(p[0]) - 128) * 256; }},
      {"S16BE", 2U,
       [](const std::uint8_t* p) { return static_cast<int>(static_cast<std::int16_t>(p[1] | (p[0] << 8))); }},
      {"S24LE", 3U,
       [](const std::uint8_t* p) {
         const auto value = static_cast<std::uint32_t>(p[0] << 8 | p[1] << 16 | static_cast<std::uint32_t>(p[2]) << 24);
         return static_cast<int>(static_cast<std::int32_t>(value) / 65536);
       }},
      {"S32LE", 4U,
       [](const std::uint8_t* p) {
         const auto value =
             static_cast<std::uint32_t>(p[0] | p[1] << 8 | p[2] << 16 | static_cast<std::uint32_t>(p[3]) << 24);
         return static_cast<int>(static_cast<std::int32_t>(value) / 65536);
       }},
      {"F32LE", 4U,
       [](const std::uint8_t* p) {
         const auto bits =
             static_cast<std::uint32_t>(p[0] | p[1] << 8 | p[2] << 16 | static_cast<std::uint32_t>(p[3]) << 24);
         float value = 0.0F;
         std::memcpy(&value, &bits, sizeof(value));
         return std::isfinite(value) ? static_cast<int>(std::clamp(value, -1.0F, 1.0F) * 32767.0F) : 0;
       }},
  };
  const auto* match = std::find_if(std::begin(kFormats), std::end(kFormats),
                                   [format](const Format& entry) { return entry.name == format; });
  if (match == std::end(kFormats) || channels <= 0 || channels > kMaxAudioChannels) {
    return false;
  }
  const auto frame_bytes = match->width * static_cast<std::size_t>(channels);
  if (bytes.empty() || bytes.size() % frame_bytes != 0U) {
    return false;
  }
  samples.resize(bytes.size() / frame_bytes);
  const auto* data = bytes.data();
  for (auto& sample : samples) {
    int sum = 0;
    for (int channel = 0; channel < channels; ++channel, data += match->width) {
      sum += match->decode(data);
    }
    sample = static_cast<std::int16_t>(sum / channels);
  }
  return true;
}

void mixToMono(const std::int16_t* interleaved, std::size_t frames, int channels, std::vector<std::int16_t>& samples) {
  samples.resize(frames);
  for (auto& sample : samples) {
    int sum = 0;
    for (int channel = 0; channel < channels; ++channel) {
      sum += *interleaved++;
    }
    sample = static_cast<std::int16_t>(sum / channels);
  }
}

void writePcm16(const std::vector<std::int16_t>& samples, std::vector<std::uint8_t>& bytes) {
  bytes.resize(samples.size() * 2U);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const auto value = static_cast<std::uint16_t>(samples[i]);
    bytes[i * 2U] = static_cast<std::uint8_t>(value & 0xffU);
    bytes[i * 2U + 1U] = static_cast<std::uint8_t>(value >> 8U);
  }
}

AudioPcmQueue::PushResult AudioPcmQueue::push(int rate, int channels, const std::vector<std::int16_t>& samples) {
  if (channels != kOutboundAudioChannels) {
    return PushResult::Invalid;
  }
  return pushDecoded(rate, samples.size(), [&samples](WriteRegion first, WriteRegion second) {
    std::copy_n(samples.data(), first.size, first.data);
    if (second.size != 0) {
      std::copy_n(samples.data() + first.size, second.size, second.data);
    }
    return true;
  });
}

AudioPcmQueue::PushResult AudioPcmQueue::prepareWrite(int rate, std::size_t count, WriteRegion& first,
                                                      WriteRegion& second) {
  if (!isSupportedAudioRate(rate) || (rate_ != 0 && rate != rate_)) {
    return PushResult::Invalid;
  }
  const auto frame_size = static_cast<std::size_t>(rate / 100);
  const auto capacity = frame_size * static_cast<std::size_t>(kAudioQueueDuration / kAudioFramePeriod);
  const auto max_chunk = frame_size * static_cast<std::size_t>(kMaxAudioChunkDuration / kAudioFramePeriod);
  if (count == 0 || count > max_chunk) {
    return PushResult::Invalid;
  }
  if (rate_ == 0) {
    samples_.resize(capacity);
  }
  const bool overflow = size_ + count > capacity;
  if (overflow) {
    const auto excess = size_ + count - capacity;
    const auto to_drop = std::min(size_, ((excess + frame_size - 1) / frame_size) * frame_size);
    head_ = (head_ + to_drop) % capacity;
    size_ -= to_drop;
  }
  const auto tail = (head_ + size_) % capacity;
  first = {samples_.data() + tail, std::min(count, capacity - tail)};
  second = {samples_.data(), count - first.size};
  return overflow ? PushResult::Overflow : PushResult::Accepted;
}

void AudioPcmQueue::pop(std::vector<std::int16_t>& destination) {
  destination.resize(frame_size_);
  const auto capacity = samples_.size();
  const auto first = std::min(frame_size_, capacity - head_);
  std::copy_n(samples_.data() + head_, first, destination.data());
  if (first < frame_size_) {
    std::copy_n(samples_.data(), frame_size_ - first, destination.data() + first);
  }
  size_ -= frame_size_;
  head_ = size_ == 0 ? 0 : (head_ + frame_size_) % capacity;
}

void AudioPcmQueue::clear() {
  head_ = 0;
  size_ = 0;
}

bool AudioPcmQueue::ready() const { return frame_size_ != 0 && size_ >= frame_size_; }

int AudioPcmQueue::rate() const { return rate_; }

} // namespace ros_portal::utils
