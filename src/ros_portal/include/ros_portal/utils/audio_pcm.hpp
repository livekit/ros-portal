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

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ros_portal::utils {

constexpr int kOutboundAudioChannels = 1;
/// @brief Largest input channel count, the range of AudioInfo's uint8 field.
constexpr int kMaxAudioChannels = 255;
constexpr std::chrono::milliseconds kAudioFramePeriod{10};
/// @brief Maximum duration of one input message, independent of buffering headroom.
constexpr std::chrono::milliseconds kMaxAudioChunkDuration{100};
/// @brief Bounded backlog allowing a maximum-size chunk to arrive early.
constexpr std::chrono::milliseconds kAudioQueueDuration{200};
/// @brief Allow one maximum-size message interval plus arrival jitter before resetting input.
constexpr std::chrono::milliseconds kAudioInputTimeout{200};
constexpr int kMinAudioRate = 8000;
constexpr int kMaxAudioRate = 48000;

/// @brief Return whether LiveKit can take 10 ms frames at this rate.
bool isSupportedAudioRate(int rate);

/// @brief Decode whole signed 16-bit little-endian samples.
bool readPcm16(const std::vector<std::uint8_t>& bytes, std::vector<std::int16_t>& samples);

/// @brief Count mono output samples for interleaved S16LE input, or return zero for invalid input.
std::size_t pcmS16LeSampleCount(int channels, std::size_t byte_count);

/// @brief Decode validated S16LE frames into sample_count mono samples.
void decodePcmS16Le(const std::uint8_t* bytes, int channels, std::int16_t* samples, std::size_t sample_count);

/// @brief Decode interleaved PCM in a GStreamer sample format and average its channels to mono.
/// @param format One of S8, U8, S16LE, S16BE, S24LE, S32LE, or F32LE. Foxglove `pcm-s16` is S16LE.
/// @param channels Interleaved channel count, 1 to kMaxAudioChannels.
/// @param bytes Whole sample frames. A partial frame is rejected.
/// @param samples Receives one 16-bit sample per input frame.
/// @return False for an unknown format, a zero channel count, or a partial or empty input.
bool readPcmMono(std::string_view format, int channels, const std::vector<std::uint8_t>& bytes,
                 std::vector<std::int16_t>& samples);

/// @brief Average interleaved 16-bit frames to mono.
/// @param interleaved First sample of `frames * channels` samples.
/// @param frames Sample frames to read.
/// @param channels Interleaved channel count, at least 1.
/// @param samples Receives one sample per frame.
void mixToMono(const std::int16_t* interleaved, std::size_t frames, int channels, std::vector<std::int16_t>& samples);

/// @brief Encode signed 16-bit samples in Foxglove's little-endian byte order.
void writePcm16(const std::vector<std::int16_t>& samples, std::vector<std::uint8_t>& bytes);

/// @brief Assemble 10 ms PCM frames with at most 200 ms of queued audio.
/// Synchronization and pacing belong to the caller.
class AudioPcmQueue {
public:
  enum class PushResult { Accepted, Overflow, Invalid };

  struct WriteRegion {
    std::int16_t* data{nullptr};
    std::size_t size{0};
  };

  /// @brief Queue up to 100 ms, rejecting invalid samples or changes in stream format.
  PushResult push(int rate, int channels, const std::vector<std::int16_t>& samples);

  /// @brief Fill and commit a mono chunk through one or two writable regions.
  /// The writer must fill both regions and return true on success. On failure, pending audio
  /// is discarded because the reservation may have reused space from the oldest queued samples.
  /// The writer must not retain the regions or call back into the queue.
  template <typename Write>
  PushResult pushDecoded(int rate, std::size_t count, const Write& write) {
    WriteRegion first;
    WriteRegion second;
    const auto result = prepareWrite(rate, count, first, second);
    if (result == PushResult::Invalid) {
      return result;
    }
    if (!write(first, second)) {
      clear();
      return PushResult::Invalid;
    }
    rate_ = rate;
    frame_size_ = static_cast<std::size_t>(rate / 100);
    size_ += count;
    return result;
  }

  /// @brief Move the next complete frame into a reusable sample buffer.
  void pop(std::vector<std::int16_t>& destination);

  /// @brief Drop pending samples while retaining the source format.
  void clear();

  /// @brief Return whether a complete 10 ms frame is ready.
  bool ready() const;

  /// @brief Return the established sample rate in Hz.
  int rate() const;

private:
  /// @brief Validate the chunk and reuse storage from any frames dropped on overflow.
  PushResult prepareWrite(int rate, std::size_t count, WriteRegion& first, WriteRegion& second);

  std::vector<std::int16_t> samples_;
  int rate_{0};
  std::size_t frame_size_{0};
  std::size_t head_{0};
  std::size_t size_{0};
};

} // namespace ros_portal::utils
