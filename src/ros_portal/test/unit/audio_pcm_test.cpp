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
#include <opus/opus.h>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <fstream>
#include <future>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include "ros_portal/audio_tracks.hpp"

namespace ros_portal::utils {
namespace {

TEST(FoxglovePcmTest, UsesLittleEndianSignedSamples) {
  const std::vector<std::int16_t> expected{-32768, -1, 0, 32767};
  std::vector<std::uint8_t> bytes;
  writePcm16(expected, bytes);
  EXPECT_EQ(bytes, (std::vector<std::uint8_t>{0, 128, 255, 255, 0, 0, 255, 127}));
  std::vector<std::int16_t> decoded;
  EXPECT_TRUE(readPcm16(bytes, decoded));
  EXPECT_EQ(decoded, expected);
  EXPECT_TRUE(readPcmMono("S16LE", 1, bytes, decoded));
  EXPECT_EQ(decoded, expected);
  bytes.pop_back();
  EXPECT_FALSE(readPcm16(bytes, decoded));
  EXPECT_FALSE(readPcmMono("S16LE", 1, bytes, decoded));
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

TEST(AudioPcmQueueTest, MaximumChunksTolerateEarlyArrival) {
  AudioPcmQueue queue;
  ASSERT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1600U, 1)), AudioPcmQueue::PushResult::Accepted);
  std::vector<std::int16_t> frame;
  // The next 100 ms chunk arrives after only 80 ms has been consumed.
  for (int i = 0; i < 8; ++i) {
    queue.pop(frame);
  }
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1600U, 2)), AudioPcmQueue::PushResult::Accepted);
  for (int i = 0; i < 12; ++i) {
    ASSERT_TRUE(queue.ready());
    queue.pop(frame);
    EXPECT_EQ(frame, std::vector<std::int16_t>(160U, i < 2 ? 1 : 2));
  }
  EXPECT_FALSE(queue.ready());
}

TEST(AudioPcmQueueTest, OverflowRetainsTheMostRecentAudio) {
  AudioPcmQueue queue;
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1600U, 1)), AudioPcmQueue::PushResult::Accepted);
  }
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1600U, 2)), AudioPcmQueue::PushResult::Overflow);
  std::vector<std::int16_t> frame;
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(queue.ready());
    queue.pop(frame);
    EXPECT_EQ(frame, std::vector<std::int16_t>(160U, i < 10 ? 1 : 2));
  }
  EXPECT_FALSE(queue.ready());
}

TEST(AudioPcmQueueTest, OverflowKeepsThePendingPartialFrame) {
  AudioPcmQueue queue;
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1550U, 1)), AudioPcmQueue::PushResult::Accepted);
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(1600U, 1)), AudioPcmQueue::PushResult::Accepted);
  EXPECT_EQ(queue.push(16000, 1, std::vector<std::int16_t>(100U, 2)), AudioPcmQueue::PushResult::Overflow);
  std::vector<std::int16_t> frame;
  for (int i = 0; i < 19; ++i) {
    ASSERT_TRUE(queue.ready());
    queue.pop(frame);
  }
  std::vector<std::int16_t> expected(110U, 1);
  expected.insert(expected.end(), 50U, 2);
  EXPECT_EQ(frame, expected);
  EXPECT_FALSE(queue.ready());
}

TEST(AudioPcmQueueTest, ReservationAndPopCanWrapAfterOverflow) {
  AudioPcmQueue queue;
  for (int i = 0; i < 2; ++i) {
    ASSERT_EQ(queue.push(8000, 1, std::vector<std::int16_t>(750U, 1)), AudioPcmQueue::PushResult::Accepted);
  }
  const auto result = queue.pushDecoded(8000, 800U, [](auto first, auto second) {
    EXPECT_EQ(first.size, 100U);
    EXPECT_EQ(second.size, 700U);
    std::fill_n(first.data, first.size, 2);
    std::fill_n(second.data, second.size, 3);
    return true;
  });
  EXPECT_EQ(result, AudioPcmQueue::PushResult::Overflow);
  std::vector<std::int16_t> expected(780U, 1);
  expected.insert(expected.end(), 100U, 2);
  expected.insert(expected.end(), 700U, 3);
  std::vector<std::int16_t> frame;
  for (std::size_t offset = 0; offset + 80U <= expected.size(); offset += 80U) {
    ASSERT_TRUE(queue.ready());
    queue.pop(frame);
    EXPECT_TRUE(std::equal(frame.begin(), frame.end(), expected.begin() + static_cast<std::ptrdiff_t>(offset)));
  }
  EXPECT_FALSE(queue.ready());
}

TEST(AudioPcmQueueTest, FailedWriteDiscardsPendingSamplesAndKeepsEstablishedRate) {
  AudioPcmQueue queue;
  const auto fail_after_write = [](auto first, auto) {
    first.data[0] = 99;
    return false;
  };
  EXPECT_EQ(queue.pushDecoded(16000, 160U, fail_after_write), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.rate(), 0);
  EXPECT_FALSE(queue.ready());

  ASSERT_EQ(queue.push(8000, 1, std::vector<std::int16_t>(80U, 1)), AudioPcmQueue::PushResult::Accepted);
  EXPECT_EQ(queue.pushDecoded(8000, 800U, fail_after_write), AudioPcmQueue::PushResult::Invalid);
  EXPECT_EQ(queue.rate(), 8000);
  EXPECT_FALSE(queue.ready());
  ASSERT_EQ(queue.push(8000, 1, std::vector<std::int16_t>(80U, 2)), AudioPcmQueue::PushResult::Accepted);
  std::vector<std::int16_t> frame;
  queue.pop(frame);
  EXPECT_EQ(frame, std::vector<std::int16_t>(80U, 2));
}

TEST(OutboundAudioTrackTest, RejectsUnsupportedCodecsAndMalformedOpus) {
  std::size_t failures = 0;
  OutboundAudioTrack track(
      "/opus", [](const std::string&, int, int) { return TopicForwarder::AudioTrackSink{}; }, []() { return true; },
      rclcpp::get_logger("outbound_audio_test"), [&](OutboundAudioTrack::Failure) { ++failures; },
      kCompressedAudioMsgType);
  foxglove_msgs::msg::CompressedAudio message;
  message.format = "mp4a.40.2";
  message.data = {3};
  EXPECT_EQ(track.enqueue(message), AudioPcmQueue::PushResult::Invalid);
  message.format = "opus";
  EXPECT_EQ(track.enqueue(message), AudioPcmQueue::PushResult::Invalid);
  // The TOC reports two frames, but the packet ends before its padding length.
  message.data = {0x83, 0x42};
  EXPECT_EQ(track.enqueue(message), AudioPcmQueue::PushResult::Invalid);
  message.data.clear();
  EXPECT_EQ(track.enqueue(message), AudioPcmQueue::PushResult::Invalid);
  track.stop();
  EXPECT_EQ(failures, 0U);
}

TEST(OutboundAudioTrackTest, CapturesCompleteFramesAndContinuesAfterTimeout) {
  using namespace std::chrono_literals;
  std::promise<std::vector<std::int16_t>> captured;
  auto result = captured.get_future();
  int captures = 0;
  int unpublished = 0;
  std::vector<OutboundAudioTrack::Failure> failures;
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
      []() { return true; }, rclcpp::get_logger("outbound_audio_test"),
      [&](OutboundAudioTrack::Failure failure) { failures.push_back(failure); });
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
  EXPECT_EQ(failures, (std::vector{OutboundAudioTrack::Failure::Capture}));
}

class OpusInputGapTest : public ::testing::TestWithParam<int> {};

TEST_P(OpusInputGapTest, MaximumPacketsPreserveStateUntilInputIsStale) {
  using namespace std::chrono_literals;
  constexpr int rate = 48000;
  constexpr int samples = 4800;
  std::unique_ptr<OpusEncoder, decltype(&opus_encoder_destroy)> encoder(
      opus_encoder_create(rate, 1, OPUS_APPLICATION_RESTRICTED_LOWDELAY, nullptr), opus_encoder_destroy);
  std::unique_ptr<OpusDecoder, decltype(&opus_decoder_destroy)> decoder(opus_decoder_create(rate, 1, nullptr),
                                                                        opus_decoder_destroy);
  std::unique_ptr<OpusRepacketizer, decltype(&opus_repacketizer_destroy)> repacketizer(opus_repacketizer_create(),
                                                                                       opus_repacketizer_destroy);
  ASSERT_TRUE(encoder);
  ASSERT_TRUE(decoder);
  ASSERT_TRUE(repacketizer);
  ASSERT_EQ(opus_encoder_ctl(encoder.get(), OPUS_SET_VBR(0)), OPUS_OK);
  std::array<foxglove_msgs::msg::CompressedAudio, 2> packets;
  std::vector<std::int16_t> expected;
  for (auto& packet : packets) {
    opus_repacketizer_init(repacketizer.get());
    // The repacketizer borrows each encoded frame until opus_repacketizer_out.
    std::array<std::array<unsigned char, 1275>, 5> encoded{};
    for (std::size_t i = 0; i < encoded.size(); ++i) {
      std::array<opus_int16, 960> pcm{};
      for (std::size_t j = 0; j < pcm.size(); ++j) {
        pcm[j] = static_cast<opus_int16>(12000.0 * std::sin(static_cast<double>(j) * 0.04));
      }
      const int bytes = opus_encode(encoder.get(), pcm.data(), 960, encoded[i].data(), 1275);
      ASSERT_GT(bytes, 0);
      ASSERT_EQ(opus_repacketizer_cat(repacketizer.get(), encoded[i].data(), bytes), OPUS_OK);
    }
    packet.format = "opus";
    packet.data.resize(16384U);
    const int bytes = opus_repacketizer_out(repacketizer.get(), packet.data.data(), 16384);
    ASSERT_GT(bytes, 0);
    packet.data.resize(static_cast<std::size_t>(bytes));
    ASSERT_EQ(opus_packet_get_nb_samples(packet.data.data(), bytes, rate), samples);
    std::array<opus_int16, samples> pcm{};
    ASSERT_EQ(opus_decode(decoder.get(), packet.data.data(), bytes, pcm.data(), samples, 0), samples);
    expected.insert(expected.end(), pcm.begin(), pcm.end());
    if (expected.size() == samples && GetParam() > 200) {
      ASSERT_EQ(opus_decoder_ctl(decoder.get(), OPUS_RESET_STATE), OPUS_OK);
    }
  }

  std::vector<std::int16_t> actual;
  std::atomic<int> elapsed_ms{0};
  std::promise<void> first_captured;
  auto first = first_captured.get_future();
  std::promise<void> captured;
  auto result = captured.get_future();
  OutboundAudioTrack track(
      "/opus_jitter",
      [&](const std::string&, int, int) {
        return TopicForwarder::AudioTrackSink{[&](const livekit::AudioFrame& frame) {
                                                actual.insert(actual.end(), frame.data().begin(), frame.data().end());
                                                if (actual.size() == samples) {
                                                  first_captured.set_value();
                                                }
                                                if (actual.size() == expected.size()) {
                                                  captured.set_value();
                                                }
                                              },
                                              []() {}};
      },
      []() { return true; }, rclcpp::get_logger("outbound_audio_test"),
      [](OutboundAudioTrack::Failure) { ADD_FAILURE() << "Unexpected audio track failure"; }, kCompressedAudioMsgType,
      [&]() { return std::chrono::steady_clock::time_point{} + std::chrono::milliseconds(elapsed_ms.load()); });
  ASSERT_EQ(track.enqueue(packets[0]), AudioPcmQueue::PushResult::Accepted);
  // Advance only after capture, exercising jitter and a genuinely stale gap.
  ASSERT_EQ(first.wait_for(2s), std::future_status::ready);
  elapsed_ms.store(GetParam());
  EXPECT_EQ(track.enqueue(packets[1]), AudioPcmQueue::PushResult::Accepted);
  EXPECT_EQ(result.wait_for(2s), std::future_status::ready);
  track.stop();
  EXPECT_EQ(actual, expected);
}

INSTANTIATE_TEST_SUITE_P(InputGaps, OpusInputGapTest, ::testing::Values(140, 240));

TEST(OutboundAudioTrackTest, SlowPublicationDoesNotReportQueueOverflow) {
  using namespace std::chrono_literals;
  std::promise<void> publishing;
  auto started = publishing.get_future();
  std::promise<void> release;
  auto resume = release.get_future();
  std::promise<void> captured;
  auto frame = captured.get_future();
  std::atomic_bool captured_once{false};
  std::promise<void> release_capture;
  auto resume_capture = release_capture.get_future();
  OutboundAudioTrack track(
      "/slow_publish",
      [&](const std::string&, int, int) {
        publishing.set_value();
        // Bound this wait so a failed assertion cannot hang worker teardown.
        EXPECT_EQ(resume.wait_for(5s), std::future_status::ready);
        return TopicForwarder::AudioTrackSink{[&](const livekit::AudioFrame&) {
                                                if (!captured_once.exchange(true)) {
                                                  captured.set_value();
                                                  EXPECT_EQ(resume_capture.wait_for(5s), std::future_status::ready);
                                                }
                                              },
                                              []() {}};
      },
      []() { return true; }, rclcpp::get_logger("outbound_audio_test"),
      [](OutboundAudioTrack::Failure) { ADD_FAILURE() << "Unexpected audio track failure"; });
  foxglove_msgs::msg::RawAudio chunk;
  chunk.sample_rate = 16000;
  chunk.number_of_channels = 1;
  chunk.format = "pcm-s16";
  writePcm16(std::vector<std::int16_t>(160U, 12), chunk.data);
  EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Accepted);
  ASSERT_EQ(started.wait_for(2s), std::future_status::ready);
  // Supply 300 ms of audio while publication is blocked. The gate makes this
  // deterministic without relying on network latency or producer scheduling.
  for (int i = 0; i < 30; ++i) {
    EXPECT_EQ(track.enqueue(chunk), AudioPcmQueue::PushResult::Accepted);
  }
  release.set_value();
  EXPECT_EQ(frame.wait_for(2s), std::future_status::ready);
  // Once published, genuine capture backpressure must still report overflow.
  AudioPcmQueue::PushResult result = AudioPcmQueue::PushResult::Accepted;
  for (int i = 0; i < 21; ++i) {
    result = track.enqueue(chunk);
  }
  EXPECT_EQ(result, AudioPcmQueue::PushResult::Overflow);
  release_capture.set_value();
  track.stop();
  EXPECT_TRUE(track.published());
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
  CapturedAudio captured;
  auto frame = captured.frame();
  OutboundAudioTrack track(
      "/audio", captured.publish(), []() { return true; }, rclcpp::get_logger("outbound_audio_test"),
      [](OutboundAudioTrack::Failure) { ADD_FAILURE() << "Unexpected audio track failure"; });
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
  CapturedAudio captured;
  auto frame = captured.frame();
  OutboundAudioTrack track(
      "/mic/audio", captured.publish(), []() { return true; }, rclcpp::get_logger("outbound_audio_test"),
      [](OutboundAudioTrack::Failure) {}, kAudioDataMsgType);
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
  CapturedAudio captured;
  auto frame = captured.frame();
  OutboundAudioTrack track(
      "/mic/audio", captured.publish(), []() { return true; }, rclcpp::get_logger("outbound_audio_test"),
      [](OutboundAudioTrack::Failure) {}, kAudioDataMsgType);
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
      []() { return true; }, rclcpp::get_logger("outbound_audio_test"), [](OutboundAudioTrack::Failure) {},
      kRawAudioMsgType, std::chrono::steady_clock::now, false);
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
} // namespace ros_portal::utils
