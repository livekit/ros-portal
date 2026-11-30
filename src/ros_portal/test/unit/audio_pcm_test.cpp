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

#include <gtest/gtest.h>

#include <future>
#include <stdexcept>

#include "audio_tracks.hpp"

namespace ros_portal {
namespace {

TEST(FoxglovePcmTest, UsesLittleEndianSignedSamples) {
  const std::vector<std::int16_t> expected{-32768, -1, 0, 32767};
  std::vector<std::uint8_t> bytes;
  writePcm16(expected, bytes);
  EXPECT_EQ(bytes, (std::vector<std::uint8_t>{0, 128, 255, 255, 0, 0, 255, 127}));
  std::vector<std::int16_t> decoded;
  EXPECT_TRUE(readPcm16(bytes, decoded));
  EXPECT_EQ(decoded, expected);
  bytes.pop_back();
  EXPECT_FALSE(readPcm16(bytes, decoded));
}

TEST(AudioPcmQueueTest, AssemblesFramesAcrossChunks) {
  AudioPcmQueue queue;
  std::vector<std::int16_t> first(100U, 1);
  std::vector<std::int16_t> second(60U, 2);
  EXPECT_EQ(queue.push(16000, 1, first), AudioPcmQueue::PushResult::Accepted);
  EXPECT_FALSE(queue.ready());
  EXPECT_EQ(queue.push(16000, 1, second), AudioPcmQueue::PushResult::Accepted);
  ASSERT_TRUE(queue.ready());
  std::vector<std::int16_t> frame;
  queue.pop(frame);
  first.insert(first.end(), second.begin(), second.end());
  EXPECT_EQ(frame, first);
  EXPECT_FALSE(queue.ready());
}

TEST(AudioPcmQueueTest, RejectsInvalidPcmAndFormatChanges) {
  AudioPcmQueue queue;
  EXPECT_EQ(queue.push(44100, 1, {1, 2}), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(48000, 2, {1, 2}), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(48000, 1, {}), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(48000, 1, std::vector<std::int16_t>(4801U)), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(48000, 1, {1}), AudioPcmQueue::PushResult::Accepted);
  queue.clear();
  EXPECT_EQ(queue.push(16000, 1, {1}), AudioPcmQueue::PushResult::Invalid);
}

TEST(AudioPcmQueueTest, OverflowRetainsTheMostRecentAudio) {
  AudioPcmQueue queue;
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1600U, 1)), AudioPcmQueue::PushResult::Accepted);
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1600U, 2)), AudioPcmQueue::PushResult::Overflow);
  std::vector<std::int16_t> frame;
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(queue.ready());
    queue.pop(frame);
    EXPECT_EQ(frame, std::vector<std::int16_t>(160U, 2));
  }
  EXPECT_FALSE(queue.ready());
}

TEST(OutboundAudioTrackTest, RejectsUnsupportedCodecsAndMalformedOpus) {
  std::atomic<std::uint64_t> publish_failures{0};
  std::atomic<std::uint64_t> capture_failures{0};
  OutboundAudioTrack track(
      "/opus", [](const std::string&, int, int) { return TopicForwarder::AudioTrackSink{}; }, []() { return true; },
      rclcpp::get_logger("outbound_audio_test"), publish_failures, capture_failures, kCompressedAudioMsgType);
  foxglove_msgs::msg::CompressedAudio message;
  message.format = "mp4a.40.2";
  message.data = {3};
  EXPECT_EQ(track.enqueue(message), AudioPcmQueue::PushResult::Invalid);
  message.format = "opus";
  EXPECT_EQ(track.enqueue(message), AudioPcmQueue::PushResult::Invalid);
  message.data.clear();
  EXPECT_EQ(track.enqueue(message), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(publish_failures.load(), 0U);
}

TEST(OutboundAudioTrackTest, CapturesCompleteFramesAndContinuesAfterTimeout) {
  using namespace std::chrono_literals;
  std::atomic<std::uint64_t> publish_failures{0};
  std::atomic<std::uint64_t> capture_failures{0};
  std::promise<std::vector<std::int16_t>> captured;
  auto result = captured.get_future();
  int captures = 0;
  int unpublished = 0;
  OutboundAudioTrack track(
      "/pcm",
      [&](const std::string& topic, int rate, int channels) {
        EXPECT_EQ(topic, "/pcm");
        EXPECT_EQ(rate, 16000);
        EXPECT_EQ(channels, 1);
        return TopicForwarder::AudioTrackSink{
            [&](const livekit::AudioFrame& pcm) {
              if (++captures == 1) {
                throw std::runtime_error("simulated capture timeout");
              }
              captured.set_value(pcm.data());
            },
            [&]() { ++unpublished; },
        };
      },
      []() { return true; }, rclcpp::get_logger("outbound_audio_test"), publish_failures, capture_failures);
  foxglove_msgs::msg::RawAudio chunk;
  chunk.sample_rate = 16000;
  chunk.number_of_channels = 1;
  chunk.format = "pcm-s16";
  writePcm16(std::vector<std::int16_t>(320U, 12), chunk.data);
  EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Accepted);
  ASSERT_EQ(result.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(result.get(), std::vector<std::int16_t>(160U, 12));
  track.stop();
  EXPECT_EQ(unpublished, 1);
  EXPECT_EQ(publish_failures.load(), 0U);
  EXPECT_EQ(capture_failures.load(), 1U);
}

} // namespace
} // namespace ros_portal
