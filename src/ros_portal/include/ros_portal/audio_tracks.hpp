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

#include <audio_common_msgs/msg/audio_data.hpp>
#include <audio_common_msgs/msg/audio_data_stamped.hpp>
#include <audio_common_msgs/msg/audio_info.hpp>
#include <condition_variable>
#include <foxglove_msgs/msg/compressed_audio.hpp>
#include <foxglove_msgs/msg/raw_audio.hpp>
#include <functional>

#include "ros_portal/topic_forwarder.hpp"
#include "ros_portal/utils/audio_pcm.hpp"

struct OpusDecoder;

namespace livekit {
class AudioStream;
} // namespace livekit

namespace ros_portal {

/// @brief One ROS PCM input and a paced, bounded LiveKit capture worker.
class OutboundAudioTrack {
public:
  /// @brief Failure reported by the worker. Publish also covers unpublishing.
  enum class Failure { Publish, Capture };

  /// @brief Monotonic clock used for input inactivity checks.
  using InputClock = std::function<std::chrono::steady_clock::time_point()>;

  /// @brief Construct a worker for a single ROS topic.
  /// @param gate_open Initial gate state. A closed gate drops input and keeps the track muted.
  /// @param on_failure Required callback invoked on the worker thread. Must not throw.
  /// @param input_clock Monotonic clock callable from subscription and worker threads. Must not throw.
  OutboundAudioTrack(std::string topic, TopicForwarder::PublishAudioTrack publish, IsRoomAvailableFn available,
                     rclcpp::Logger logger, std::function<void(Failure)> on_failure,
                     std::string_view ros_type = kRawAudioMsgType,
                     InputClock input_clock = std::chrono::steady_clock::now, bool gate_open = true);
  ~OutboundAudioTrack();

  /// @brief Validate and enqueue audio from the ROS subscription callback.
  utils::AudioPcmQueue::PushResult enqueue(const foxglove_msgs::msg::RawAudio& message);
  /// @brief Decode a complete Opus packet and enqueue its mono PCM.
  utils::AudioPcmQueue::PushResult enqueue(const foxglove_msgs::msg::CompressedAudio& message);
  /// @brief Decode an audio_common chunk with the last AudioInfo and enqueue its mono PCM.
  /// @return Invalid until an AudioInfo with a supported format arrives.
  utils::AudioPcmQueue::PushResult enqueue(const audio_common_msgs::msg::AudioData& message);
  /// @brief Decode the chunk of a stamped audio_common message. The stamp is not used.
  utils::AudioPcmQueue::PushResult enqueue(const audio_common_msgs::msg::AudioDataStamped& message);
  /// @brief Store the format of later audio_common chunks. A format change resets decoder state.
  void setInfo(const audio_common_msgs::msg::AudioInfo& info);
  /// @brief Return the ROS message type of the worker's subscription.
  std::string_view rosType() const { return ros_type_; }
  /// @brief Drop queued PCM on a connection or source discontinuity.
  void discard();
  /// @brief Open or close the gate. The worker applies the mute state to a published track.
  /// @param open True to accept and send audio, false to drop input and mute.
  void setGateOpen(bool open);
  /// @brief Signal, join, and unpublish on removal. Call from the owner only.
  void stop();
  /// @brief Return whether publication has succeeded.
  bool published() const { return published_.load(); }

private:
  /// @brief Retain the latest chunk during publication, drop stale PCM, and check rate changes.
  /// @note Requires the worker mutex.
  void prepareInput(int rate);
  /// @brief Reset invalid input or wake the worker after committing PCM.
  utils::AudioPcmQueue::PushResult finishEnqueue(utils::AudioPcmQueue::PushResult result);
  /// @brief Clear queued samples and decoder state with the worker mutex held.
  void resetInput();
  /// @brief Queue converted audio_common PCM with the worker mutex held.
  utils::AudioPcmQueue::PushResult enqueuePcm(int rate);
  /// @brief Decode buffered MP3 frames and enqueue them with the worker mutex held.
  utils::AudioPcmQueue::PushResult enqueueMp3(const std::vector<std::uint8_t>& data);
  /// @brief Pace complete frames and keep SDK calls on this worker.
  void run();

  std::string topic_;
  std::string ros_type_;
  TopicForwarder::PublishAudioTrack publish_;
  IsRoomAvailableFn available_;
  rclcpp::Logger logger_;
  std::function<void(Failure)> on_failure_;
  InputClock input_clock_;
  std::mutex mutex_;
  std::condition_variable changed_;
  utils::AudioPcmQueue queue_;
  std::vector<std::int16_t> opus_scratch_;
  std::vector<std::int16_t> pcm_;
  std::unique_ptr<OpusDecoder, void (*)(OpusDecoder*)> decoder_;
  std::optional<audio_common_msgs::msg::AudioInfo> info_;
  struct Mp3Decoder;
  std::unique_ptr<Mp3Decoder> mp3_;
  std::vector<std::uint8_t> mp3_input_;
  std::vector<std::int16_t> mp3_pcm_;
  std::chrono::steady_clock::time_point last_chunk_{};
  int logged_rate_change_{0};
  // Protected by mutex_; retain only the latest input chunk during SDK publication.
  bool publishing_{false};
  bool stopped_{false};
  bool gate_open_;
  bool gate_changed_{false};
  std::atomic_bool published_{false};
  std::thread thread_;
};

using AudioWriterGid = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;

/// @brief One decoded remote audio stream and its typed ROS publisher.
class InboundAudioTrack {
public:
  /// @brief Publish one decoded SDK frame on ROS. It owns the ROS publishers.
  using Publish = std::function<void(const livekit::AudioFrame&)>;

  /// @brief Identify the incoming track and its resolved ROS output.
  struct Route {
    std::string name;
    std::string identity;
    std::string topic;
  };

  /// @brief The caller registers the GIDs before starting frame delivery.
  InboundAudioTrack(Route route, Publish publish, std::vector<AudioWriterGid> writer_gids,
                    std::shared_ptr<livekit::AudioStream> stream,
                    std::shared_ptr<livekit::RemoteTrackPublication> publication, IsRoomAvailableFn available,
                    std::function<bool()> has_consumer, rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger,
                    std::atomic<std::uint64_t>& failures);
  ~InboundAudioTrack();

  /// @brief Start the reader after registration in the feedback filter.
  void start();
  /// @brief Close the SDK stream and join the reader.
  void stop();
  /// @brief Update SDK delivery according to downstream ROS subscriptions.
  void updateDemand();

  /// @brief Return the resolved ROS output topic.
  const std::string& topic() const { return route_.topic; }
  /// @brief Return ROS and RMW buffer writer IDs for feedback suppression.
  const std::vector<AudioWriterGid>& gids() const { return writer_gids_; }
  /// @brief Return whether the reader remains alive.
  bool alive() const { return alive_.load(); }
  /// @brief Return whether remote media delivery is paused.
  bool paused() const { return paused_.load(); }

private:
  /// @brief Read PCM and publish it while the room and ROS consumer are available.
  void run();

  Route route_;
  Publish publish_;
  std::vector<AudioWriterGid> writer_gids_;
  std::shared_ptr<livekit::AudioStream> stream_;
  std::shared_ptr<livekit::RemoteTrackPublication> publication_;
  IsRoomAvailableFn available_;
  std::function<bool()> has_consumer_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  std::atomic<std::uint64_t>& failures_;
  std::mutex demand_mutex_;
  std::atomic_bool stopped_{false};
  std::atomic_bool alive_{false};
  std::atomic_bool paused_{false};
  std::atomic_bool wanted_{false};
  std::thread thread_;
};

/// @brief Create the ROS publishers for decoded inbound audio and return the per-frame publish step.
/// @param node Interfaces of the node that owns the publishers.
/// @param topic Resolved ROS output topic.
/// @param type kRawAudioMsgType, kAudioDataMsgType, or kAudioDataStampedMsgType. The audio_common types also
/// publish a latched AudioInfo on audioInfoTopic(topic) when the frame format changes.
/// @param qos QoS of the audio publisher.
/// @param clock Clock for message stamps.
/// @param publishers Receives every created publisher, for writer GID registration.
InboundAudioTrack::Publish makeInboundAudioPublish(const TopicForwarder::NodeInterfaces& node, const std::string& topic,
                                                   std::string_view type, const rclcpp::QoS& qos,
                                                   const rclcpp::Clock::SharedPtr& clock,
                                                   std::vector<rclcpp::PublisherBase::SharedPtr>& publishers);

} // namespace ros_portal
