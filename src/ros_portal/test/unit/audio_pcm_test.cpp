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

#include <condition_variable>
#include <fstream>
#include <future>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include "ros_portal/audio_tracks.hpp"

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

TEST(AudioPcmFormatTest, DecodesGStreamerFormatsAndMixesToMono) {
  std::vector<std::int16_t> mono;
  EXPECT_TRUE(readPcmMono("S16LE", 2, {0x00, 0x10, 0x00, 0x30}, mono));
  EXPECT_EQ(mono, (std::vector<std::int16_t>{0x2000}));
  EXPECT_TRUE(readPcmMono("S16BE", 1, {0x12, 0x34}, mono));
  EXPECT_EQ(mono, (std::vector<std::int16_t>{0x1234}));
  EXPECT_TRUE(readPcmMono("U8", 1, {0, 128, 255}, mono));
  EXPECT_EQ(mono, (std::vector<std::int16_t>{-32768, 0, 32512}));
  EXPECT_TRUE(readPcmMono("S8", 1, {0x80, 0x7f}, mono));
  EXPECT_EQ(mono, (std::vector<std::int16_t>{-32768, 32512}));
  EXPECT_TRUE(readPcmMono("S24LE", 1, {0x00, 0x34, 0x12, 0x00, 0x00, 0x80}, mono));
  EXPECT_EQ(mono, (std::vector<std::int16_t>{0x1234, -32768}));
  EXPECT_TRUE(readPcmMono("S32LE", 1, {0x00, 0x00, 0x34, 0x12}, mono));
  EXPECT_EQ(mono, (std::vector<std::int16_t>{0x1234}));
  EXPECT_TRUE(readPcmMono("F32LE", 1, {0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x00, 0xc0}, mono));
  EXPECT_EQ(mono, (std::vector<std::int16_t>{16383, -32767}));

  EXPECT_FALSE(readPcmMono("S16LE", 2, {0, 0}, mono));
  EXPECT_FALSE(readPcmMono("S16LE", 0, {0, 0}, mono));
  EXPECT_FALSE(readPcmMono("S16LE", 1, {}, mono));
  EXPECT_FALSE(readPcmMono("F64LE", 1, std::vector<std::uint8_t>(8U), mono));
}

TEST(AudioPcmFormatTest, AudioInfoTopicIsTheSiblingAudioInfo) {
  EXPECT_EQ(audioInfoTopic("/mic/audio"), "/mic/audio_info");
  EXPECT_EQ(audioInfoTopic("/mic/audio_stamped"), "/mic/audio_info");
  EXPECT_EQ(audioInfoTopic("/audio"), "/audio_info");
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
  EXPECT_EQ(queue.push(44150, 1, {1, 2}), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(96000, 1, {1, 2}), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(48000, 2, {1, 2}), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(48000, 1, {}), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(48000, 1, std::vector<std::int16_t>(4801U)), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.push(48000, 1, {1}), AudioPcmQueue::PushResult::Accepted);
  queue.clear();
  EXPECT_EQ(queue.push(16000, 1, {1}), AudioPcmQueue::PushResult::Invalid);
}

TEST(AudioPcmQueueTest, AcceptsRatesInWholeTenMillisecondFrames) {
  for (const int rate : {8000, 22000, 44100, 48000}) {
    AudioPcmQueue queue;
    EXPECT_EQ(queue.push(rate, 1, std::vector<std::int16_t>(static_cast<std::size_t>(rate / 100))),
              AudioPcmQueue::PushResult::Accepted)
        << rate;
    EXPECT_TRUE(queue.ready()) << rate;
  }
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

TEST(AudioPcmQueueTest, OverflowKeepsThePendingPartialFrame) {
  AudioPcmQueue queue;
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1550U, 1)), AudioPcmQueue::PushResult::Accepted);
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(100U, 2)), AudioPcmQueue::PushResult::Overflow);
  std::vector<std::int16_t> frame;
  for (int i = 0; i < 9; ++i) {
    ASSERT_TRUE(queue.ready());
    queue.pop(frame);
  }
  std::vector<std::int16_t> expected(110U, 1);
  expected.insert(expected.end(), 50U, 2);
  EXPECT_EQ(frame, expected);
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

/// Capture the first frame that the worker publishes, with its rate.
class CapturedAudio {
public:
  TopicForwarder::PublishAudioTrack publish() {
    return [this](const std::string&, int rate, int) {
      rate_.store(rate);
      return TopicForwarder::AudioTrackSink{[this](const livekit::AudioFrame& frame) {
                                              if (!set_.exchange(true)) {
                                                frame_.set_value(frame.data());
                                              }
                                            },
                                            []() {}};
    };
  }
  std::future<std::vector<std::int16_t>> frame() { return frame_.get_future(); }
  int rate() const { return rate_.load(); }

private:
  std::promise<std::vector<std::int16_t>> frame_;
  std::atomic_bool set_{false};
  std::atomic<int> rate_{0};
};

TEST(OutboundAudioTrackTest, RawAudioMixesChannelsToMono) {
  using namespace std::chrono_literals;
  std::atomic<std::uint64_t> publish_failures{0};
  std::atomic<std::uint64_t> capture_failures{0};
  CapturedAudio captured;
  auto frame = captured.frame();
  OutboundAudioTrack track(
      "/audio", captured.publish(), []() { return true; }, rclcpp::get_logger("outbound_audio_test"), publish_failures,
      capture_failures);
  foxglove_msgs::msg::RawAudio chunk;
  chunk.format = "pcm-s16";
  chunk.sample_rate = 16000U;
  chunk.number_of_channels = 2U;
  // 160 stereo frames, each with left 100 and right 300.
  for (int i = 0; i < 160; ++i) {
    chunk.data.insert(chunk.data.end(), {100, 0, 0x2c, 0x01});
  }
  EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Accepted);
  ASSERT_EQ(frame.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(frame.get(), std::vector<std::int16_t>(160U, 200));
  EXPECT_EQ(captured.rate(), 16000);
}

audio_common_msgs::msg::AudioInfo audioInfo(std::string coding, std::string sample_format, std::uint32_t rate,
                                            std::uint8_t channels) {
  audio_common_msgs::msg::AudioInfo info;
  info.coding_format = std::move(coding);
  info.sample_format = std::move(sample_format);
  info.sample_rate = rate;
  info.channels = channels;
  return info;
}

TEST(OutboundAudioTrackTest, AudioDataWaitsForAudioInfoThenMixesWaveToMono) {
  using namespace std::chrono_literals;
  std::atomic<std::uint64_t> publish_failures{0};
  std::atomic<std::uint64_t> capture_failures{0};
  CapturedAudio captured;
  auto frame = captured.frame();
  OutboundAudioTrack track(
      "/mic/audio", captured.publish(), []() { return true; }, rclcpp::get_logger("outbound_audio_test"),
      publish_failures, capture_failures, kAudioDataMsgType);
  audio_common_msgs::msg::AudioData chunk;
  // 160 stereo S16LE frames, each with left 100 and right 300.
  for (int i = 0; i < 160; ++i) {
    chunk.data.insert(chunk.data.end(), {100, 0, 0x2c, 0x01});
  }
  EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Invalid);
  track.setInfo(audioInfo("mp4", "S16LE", 16000U, 2U));
  EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Invalid);
  track.setInfo(audioInfo("wave", "S16LE", 16000U, 2U));
  audio_common_msgs::msg::AudioDataStamped stamped;
  stamped.audio = chunk;
  EXPECT_EQ(track.enqueue(stamped), AudioPcmQueue::PushResult::Accepted);
  ASSERT_EQ(frame.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(frame.get(), std::vector<std::int16_t>(160U, 200));
  EXPECT_EQ(captured.rate(), 16000);
}

TEST(OutboundAudioTrackTest, DecodesMp3SplitAcrossChunks) {
  using namespace std::chrono_literals;
  std::ifstream file(ROS_PORTAL_TEST_DATA_DIR "/tone_500hz_16k_mono.mp3", std::ios::binary);
  const std::vector<std::uint8_t> mp3{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
  ASSERT_GT(mp3.size(), 1000U);
  std::atomic<std::uint64_t> publish_failures{0};
  std::atomic<std::uint64_t> capture_failures{0};
  CapturedAudio captured;
  auto frame = captured.frame();
  OutboundAudioTrack track(
      "/mic/audio", captured.publish(), []() { return true; }, rclcpp::get_logger("outbound_audio_test"),
      publish_failures, capture_failures, kAudioDataMsgType);
  track.setInfo(audioInfo("mp3", "S16LE", 16000U, 1U));
  // Odd chunk sizes cut frames, as GStreamer buffers do.
  audio_common_msgs::msg::AudioData chunk;
  for (std::size_t offset = 0; offset < mp3.size(); offset += 37U) {
    chunk.data.assign(mp3.begin() + static_cast<std::ptrdiff_t>(offset),
                      mp3.begin() + static_cast<std::ptrdiff_t>(std::min(offset + 37U, mp3.size())));
    EXPECT_NE(track.enqueue(chunk), AudioPcmQueue::PushResult::Invalid) << offset;
  }
  ASSERT_EQ(frame.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(frame.get().size(), 160U);
  EXPECT_EQ(captured.rate(), 16000);
}

TEST(OutboundAudioTrackTest, ClosedGateDropsInputAndMutesPublishedTrack) {
  using namespace std::chrono_literals;
  std::atomic<std::uint64_t> publish_failures{0};
  std::atomic<std::uint64_t> capture_failures{0};
  std::mutex mutex;
  std::condition_variable changed;
  int publishes = 0;
  int captures = 0;
  std::vector<bool> mutes;
  OutboundAudioTrack track(
      "/pcm",
      [&](const std::string&, int, int) {
        const std::lock_guard<std::mutex> lock(mutex);
        ++publishes;
        return TopicForwarder::AudioTrackSink{
            [&](const livekit::AudioFrame&) {
              const std::lock_guard<std::mutex> lock(mutex);
              ++captures;
              changed.notify_all();
            },
            []() {},
            [&](bool muted) {
              const std::lock_guard<std::mutex> lock(mutex);
              mutes.push_back(muted);
              changed.notify_all();
            },
        };
      },
      []() { return true; }, rclcpp::get_logger("outbound_audio_test"), publish_failures, capture_failures,
      kRawAudioMsgType, false);
  foxglove_msgs::msg::RawAudio chunk;
  chunk.sample_rate = 16000;
  chunk.number_of_channels = 1;
  chunk.format = "pcm-s16";
  writePcm16(std::vector<std::int16_t>(160U, 7), chunk.data);
  const auto wait_for = [&](const auto& done) {
    std::unique_lock<std::mutex> lock(mutex);
    return changed.wait_for(lock, 2s, done);
  };

  // A closed gate drops audio, so the track is never published.
  EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Accepted);
  std::this_thread::sleep_for(50ms);
  {
    const std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(publishes, 0);
  }

  track.setGateOpen(true);
  EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Accepted);
  ASSERT_TRUE(wait_for([&] { return captures == 1; }));

  track.setGateOpen(false);
  ASSERT_TRUE(wait_for([&] { return mutes == std::vector<bool>{true}; }));
  EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Accepted);
  std::this_thread::sleep_for(50ms);

  track.setGateOpen(true);
  ASSERT_TRUE(wait_for([&] { return mutes == std::vector<bool>{true, false}; }));
  track.stop();
  const std::lock_guard<std::mutex> lock(mutex);
  EXPECT_EQ(publishes, 1);
  EXPECT_EQ(captures, 1);
}

} // namespace
} // namespace ros_portal
