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

#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ros_portal {

inline constexpr int kOutboundAudioChannels = 1;
inline constexpr std::chrono::milliseconds kAudioFramePeriod{10};
inline constexpr std::chrono::milliseconds kAudioQueueDuration{100};

/// @brief Decode whole signed 16-bit little-endian samples.
inline bool readPcm16(const std::vector<std::uint8_t>& bytes, std::vector<std::int16_t>& samples) {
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

/// @brief Encode signed 16-bit samples in Foxglove's little-endian byte order.
inline void writePcm16(const std::vector<std::int16_t>& samples, std::vector<std::uint8_t>& bytes) {
  bytes.resize(samples.size() * 2U);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const auto value = static_cast<std::uint16_t>(samples[i]);
    bytes[i * 2U] = static_cast<std::uint8_t>(value & 0xffU);
    bytes[i * 2U + 1U] = static_cast<std::uint8_t>(value >> 8U);
  }
}

/// @brief Assemble 10 ms PCM frames with at most 100 ms of queued audio.
/// Synchronization and pacing belong to the caller.
class AudioPcmQueue {
public:
  enum class PushResult { Accepted, Overflow, Invalid };

  /// @brief Queue a chunk, rejecting invalid samples or changes in stream format.
  PushResult push(int rate, int channels, const std::vector<std::int16_t>& samples) {
    if ((rate != 16000 && rate != 48000) || channels != kOutboundAudioChannels) {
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

  /// @brief Move the next complete frame into a reusable sample buffer.
  void pop(std::vector<std::int16_t>& destination) {
    const auto end = samples_.begin() + static_cast<std::ptrdiff_t>(frame_size_);
    destination.assign(samples_.begin(), end);
    samples_.erase(samples_.begin(), end);
  }

  /// @brief Drop pending samples while retaining the source format.
  void clear() { samples_.clear(); }

  /// @brief Return whether a complete 10 ms frame is ready.
  bool ready() const { return frame_size_ != 0 && samples_.size() >= frame_size_; }

  /// @brief Return the established sample rate in Hz.
  int rate() const { return rate_; }

private:
  std::vector<std::int16_t> samples_;
  int rate_{0};
  std::size_t frame_size_{0};
};

} // namespace ros_portal
