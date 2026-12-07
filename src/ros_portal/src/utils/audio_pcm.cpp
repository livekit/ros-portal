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

namespace ros_portal {

bool isSupportedAudioRate(int rate) { return rate >= kMinAudioRate && rate <= kMaxAudioRate && rate % 100 == 0; }

bool readPcm16(const std::vector<std::uint8_t>& bytes, std::vector<std::int16_t>& samples) {
  if (bytes.empty() || bytes.size() % 2U != 0U) {
    return false;
  }
  samples.resize(bytes.size() / 2U);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const int value = bytes[i * 2U] + (static_cast<int>(bytes[i * 2U + 1U]) << 8);
    samples[i] = static_cast<std::int16_t>(value < 32768 ? value : value - 65536);
  }
  return true;
}

bool readPcmMono(std::string_view format, int channels, const std::vector<std::uint8_t>& bytes,
                 std::vector<std::int16_t>& samples) {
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
      {"S16LE", 2U,
       [](const std::uint8_t* p) { return static_cast<int>(static_cast<std::int16_t>(p[0] | (p[1] << 8))); }},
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
  if (!isSupportedAudioRate(rate) || channels != kOutboundAudioChannels) {
    return PushResult::Invalid;
  }
  const auto frame_size = static_cast<std::size_t>(rate / 100);
  const auto capacity = frame_size * 10U;
  if (samples.empty() || samples.size() > capacity || (rate_ != 0 && rate != rate_)) {
    return PushResult::Invalid;
  }
  if (rate_ == 0) {
    samples_.reserve(capacity);
    rate_ = rate;
    frame_size_ = frame_size;
  }
  const bool overflow = samples_.size() + samples.size() > capacity;
  if (overflow) {
    const auto excess = samples_.size() + samples.size() - capacity;
    const auto to_drop = std::min(samples_.size(), ((excess + frame_size_ - 1) / frame_size_) * frame_size_);
    samples_.erase(samples_.begin(), samples_.begin() + static_cast<std::ptrdiff_t>(to_drop));
    // A discontinuity also invalidates any old incomplete frame.
    samples_.resize(samples_.size() - samples_.size() % frame_size_);
  }
  samples_.insert(samples_.end(), samples.begin(), samples.end());
  return overflow ? PushResult::Overflow : PushResult::Accepted;
}

void AudioPcmQueue::pop(std::vector<std::int16_t>& destination) {
  const auto end = samples_.begin() + static_cast<std::ptrdiff_t>(frame_size_);
  destination.assign(samples_.begin(), end);
  samples_.erase(samples_.begin(), end);
}

void AudioPcmQueue::clear() { samples_.clear(); }

bool AudioPcmQueue::ready() const { return frame_size_ != 0 && samples_.size() >= frame_size_; }

int AudioPcmQueue::rate() const { return rate_; }

} // namespace ros_portal
