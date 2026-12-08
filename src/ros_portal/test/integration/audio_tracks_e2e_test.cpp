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
#include <livekit/audio_frame.h>
#include <livekit/audio_source.h>
#include <livekit/local_audio_track.h>
#include <livekit/local_participant.h>
#include <livekit/room.h>
#include <opus/opus.h>

#include <algorithm>
#include <atomic>
#include <audio_common_msgs/msg/audio_data.hpp>
#include <audio_common_msgs/msg/audio_info.hpp>
#include <cmath>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <foxglove_msgs/msg/compressed_audio.hpp>
#include <foxglove_msgs/msg/raw_audio.hpp>
#include <functional>
#include <thread>

#include "ros_portal/utils/audio_pcm.hpp"
#include "ros_portal/utils/ros_utils.hpp"
#include "ros_portal_e2e_fixture.hpp"

namespace ros_portal::test {
namespace {

using namespace std::chrono_literals;
using RawAudio = foxglove_msgs::msg::RawAudio;
using CompressedAudio = foxglove_msgs::msg::CompressedAudio;
constexpr char kAudioTopic[] = "/e2e_audio";
constexpr int kToneHz = 500;
constexpr double kTwoPi = 6.283185307179586;

class ToneSource {
public:
  explicit ToneSource(const std::function<void()>& send, std::chrono::milliseconds period = 10ms)
      : thread_([this, send, period] {
          try {
            auto next = std::chrono::steady_clock::now();
            while (!stopped_.load()) {
              send();
              next += period;
              std::this_thread::sleep_until(next);
            }
          } catch (const std::exception& error) {
            ADD_FAILURE() << "PCM source failed: " << error.what();
          }
        }) {}

  ~ToneSource() {
    stopped_.store(true);
    thread_.join();
  }

private:
  std::atomic_bool stopped_{false};
  std::thread thread_;
};

std::vector<std::int16_t> tone(int rate, int frames = 1) {
  std::vector<std::int16_t> samples;
  for (int i = 0; i < (rate / 100) * frames; ++i) {
    const double phase = kTwoPi * kToneHz * i / rate;
    samples.push_back(static_cast<std::int16_t>(10000.0 * std::sin(phase)));
  }
  return samples;
}

bool hasTone(const std::vector<std::int16_t>& pcm) {
  double in_phase = 0.0;
  double quadrature = 0.0;
  for (std::size_t i = 0; i < pcm.size(); ++i) {
    const double phase = kTwoPi * kToneHz * static_cast<double>(i) / 48000;
    in_phase += pcm[i] * std::cos(phase);
    quadrature += pcm[i] * std::sin(phase);
  }
  return std::hypot(in_phase, quadrature) * 2.0 / static_cast<double>(pcm.size()) > 2000.0;
}

bool isDecodedTone(const RawAudio& frame) {
  std::vector<std::int16_t> pcm;
  return frame.sample_rate == 48000 && frame.number_of_channels == 1 && frame.format == "pcm-s16" &&
         frame.timestamp.sec > 0 && frame.data.size() == 960U && utils::readPcm16(frame.data, pcm) && hasTone(pcm);
}

TEST_F(RosPortalTestE2E, BridgesBidirectionalAudioWithoutReplayingRemoteSamples) {
  constexpr char data_route[] =
      "    - topic: '/audio_probe_.*|/e2e_.*'\n"
      "      direction: bidirectional\n";
  initializeRuntime(kAudioTopic, kAudioTopic, "/audio_probe_a", "/audio_probe_b", false, false, "", "", data_route);
  ASSERT_FALSE(HasFatalFailure());

  std::atomic<unsigned> valid_frames{0};
  auto subscription = robotBNode()->create_subscription<RawAudio>(kAudioTopic, 10, [&](const RawAudio& frame) {
    if (isDecodedTone(frame)) {
      ++valid_frames;
    }
  });
  auto publisher = robotANode()->create_publisher<RawAudio>(kAudioTopic, 10);
  ASSERT_TRUE(waitFor([&]() { return publisher->get_subscription_count() > 0; }, kGraphTimeout));
  RawAudio frame;
  frame.sample_rate = 48000;
  frame.number_of_channels = 1;
  frame.format = "pcm-s16";
  utils::writePcm16(tone(static_cast<int>(frame.sample_rate)), frame.data);

  const ToneSource source([&]() { publisher->publish(frame); });
  ASSERT_TRUE(waitFor([&]() { return valid_frames.load() >= 20; }, kMessageTimeout))
      << "Expected a decoded 500 Hz mono tone";
  EXPECT_TRUE(verifyDirection(publisherA(), robotBNode(), "/audio_probe_a", "/audio_probe_a",
                              "DataTrack alongside AudioTrack"));
  EXPECT_EQ(robotANode()->count_publishers(kAudioTopic), 1U)
      << "The receiver sent a new track back from its own ROS publisher";
  EXPECT_EQ(robotBNode()->count_subscribers(kAudioTopic), 1U)
      << "The receiver subscribed to its own inbound audio publisher";
}

TEST_F(RosPortalTestE2E, BridgesFoxgloveOpusToRawAudio) {
  initializeRuntime(kAudioTopic, kAudioTopic, "/audio_probe_a", "/audio_probe_b");
  ASSERT_FALSE(HasFatalFailure());

  std::atomic<unsigned> valid_frames{0};
  auto subscription = robotBNode()->create_subscription<RawAudio>(kAudioTopic, 10, [&](const RawAudio& frame) {
    if (isDecodedTone(frame)) {
      ++valid_frames;
    }
  });
  auto publisher = robotANode()->create_publisher<CompressedAudio>(kAudioTopic, 10);
  ASSERT_TRUE(waitFor([&]() { return publisher->get_subscription_count() > 0; }, kGraphTimeout));
  std::unique_ptr<OpusEncoder, decltype(&opus_encoder_destroy)> encoder(
      opus_encoder_create(48000, 1, OPUS_APPLICATION_AUDIO, nullptr), opus_encoder_destroy);
  ASSERT_TRUE(encoder);
  const auto pcm = tone(48000, 2);
  CompressedAudio packet;
  packet.format = "opus";
  const ToneSource source(
      [&]() {
        packet.data.resize(4000U);
        const int size = opus_encode(encoder.get(), pcm.data(), static_cast<int>(pcm.size()), packet.data.data(),
                                     static_cast<opus_int32>(packet.data.size()));
        if (size <= 0) {
          throw std::runtime_error("failed to encode test tone");
        }
        packet.data.resize(static_cast<std::size_t>(size));
        publisher->publish(packet);
      },
      20ms);
  ASSERT_TRUE(waitFor([&]() { return valid_frames.load() >= 20; }, kMessageTimeout))
      << "Expected Opus input to arrive as a decoded 500 Hz mono tone";
  EXPECT_EQ(robotANode()->count_publishers(kAudioTopic), 1U);
}

TEST_F(RosPortalTestE2E, BridgesAudioCommonWaveAndInfersTheInboundType) {
  using AudioData = audio_common_msgs::msg::AudioData;
  using AudioInfo = audio_common_msgs::msg::AudioInfo;
  initializeRuntime(kAudioTopic, kAudioTopic, "/audio_probe_a", "/audio_probe_b");
  ASSERT_FALSE(HasFatalFailure());

  // An AudioData subscriber on B makes the receiver publish AudioData instead of RawAudio.
  std::atomic<unsigned> valid_frames{0};
  auto subscription = robotBNode()->create_subscription<AudioData>(kAudioTopic, 10, [&](const AudioData& chunk) {
    std::vector<std::int16_t> pcm;
    if (chunk.data.size() == 960U && utils::readPcm16(chunk.data, pcm) && hasTone(pcm)) {
      ++valid_frames;
    }
  });
  std::atomic_bool received_info{false};
  auto info_subscription = robotBNode()->create_subscription<AudioInfo>(
      "/audio_info", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(), [&](const AudioInfo& info) {
        received_info.store(info.sample_rate == 48000U && info.channels == 1U && info.sample_format == "S16LE" &&
                            info.coding_format == "wave");
      });

  // Send 16 kHz stereo U8, as audio_capture can, so decoding and mixing are part of the path.
  AudioInfo info;
  info.channels = 2U;
  info.sample_rate = 16000U;
  info.sample_format = "U8";
  info.coding_format = "wave";
  auto info_publisher =
      robotANode()->create_publisher<AudioInfo>("/audio_info", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
  info_publisher->publish(info);
  auto publisher = robotANode()->create_publisher<AudioData>(kAudioTopic, 10);
  ASSERT_TRUE(waitFor([&]() { return publisher->get_subscription_count() > 0; }, kGraphTimeout));
  AudioData chunk;
  for (const auto sample : tone(16000)) {
    const auto value = static_cast<std::uint8_t>((sample >> 8) + 128);
    chunk.data.insert(chunk.data.end(), {value, value});
  }

  const ToneSource source([&]() { publisher->publish(chunk); });
  ASSERT_TRUE(waitFor([&]() { return valid_frames.load() >= 20; }, kMessageTimeout))
      << "Expected AudioData with a decoded 500 Hz tone";
  EXPECT_TRUE(waitFor([&]() { return received_info.load(); }, kGraphTimeout))
      << "Expected a latched AudioInfo for 48 kHz mono S16LE wave";
  EXPECT_EQ(robotANode()->count_publishers(kAudioTopic), 1U);
}

TEST_F(RosPortalTestE2E, ReceivesPreexistingNativeTrackWhenRosDemandAppears) {
  ASSERT_TRUE(configured()) << "LIVEKIT_URL, LIVEKIT_TOKEN_A, and LIVEKIT_TOKEN_B must be set";

  livekit::Room room;
  ASSERT_TRUE(room.connect(liveKitUrl(), tokenA(), {}));
  const auto participant = room.localParticipant().lock();
  ASSERT_TRUE(participant);
  auto audio = std::make_shared<livekit::AudioSource>(16000, 1);
  const auto track = participant->publishAudioTrack("e2e_audio", audio, livekit::TrackSource::SOURCE_MICROPHONE);
  ASSERT_TRUE(track);
  auto frame = livekit::AudioFrame(tone(16000), 16000, 1, 160);

  initializeInboundOnlyRuntime(kAudioTopic, true);
  ASSERT_FALSE(HasFatalFailure());
  const auto topic = utils::liveKitToRosTopicName(participant->identity(), kAudioTopic).value_or("");
  ASSERT_FALSE(topic.empty());
  ASSERT_TRUE(waitFor([&]() { return robotBNode()->count_publishers(topic) == 1U; }, kGraphTimeout));
  std::atomic_bool paused{false};
  auto diagnostics = robotBNode()->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [&paused](const diagnostic_msgs::msg::DiagnosticArray& message) {
        for (const auto& status : message.status) {
          for (const auto& value : status.values) {
            if (value.key == "inbound.audio_tracks_paused" && value.value == "1") {
              paused.store(true);
            }
          }
        }
      });
  ASSERT_TRUE(waitFor([&]() { return paused.load(); }, kGraphTimeout));

  std::atomic<unsigned> good_frames{0};
  auto subscription = robotBNode()->create_subscription<RawAudio>(topic, 10, [&](const RawAudio& msg) {
    if (isDecodedTone(msg)) {
      ++good_frames;
    }
  });
  {
    const ToneSource source([&]() { audio->captureFrame(frame); });
    ASSERT_TRUE(waitFor([&]() { return good_frames.load() >= 10; }, kMessageTimeout));
  }
  ASSERT_TRUE(track->publication());
  participant->unpublishTrack(track->publication()->sid());
  EXPECT_TRUE(waitFor([&]() { return robotBNode()->count_publishers(topic) == 0U; }, kGraphTimeout));
}

} // namespace
} // namespace ros_portal::test
