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

#include "ros_portal/topic_forwarder.hpp"

#include <livekit/data_track_stream.h>
#include <livekit/remote_data_track.h>
#include <livekit/remote_track_publication.h>
#include <livekit/track.h>
#include <livekit/video_stream.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_status_wrapper.hpp>
#include <exception>
#include <rclcpp/create_generic_publisher.hpp>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/create_subscription.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ros_portal/audio_tracks.hpp"
#include "ros_portal/introspection/introspection_utils.hpp"
#include "ros_portal/utils/generic_subscription.hpp"
#include "ros_portal/utils/image_conversion.hpp"
#include "ros_portal/utils/reader_alive_guard.hpp"
#include "ros_portal/utils/ros_utils.hpp"
#include "ros_portal/utils/topic_matcher.hpp"
#include "ros_portal/utils/video_frame_metadata.hpp"

#ifdef BUILD_TESTING
#include "testing/message_observer.hpp"
std::atomic<ros_portal::test::MessageObserver*> ros_portal::test::message_observer{nullptr};
#endif

namespace ros_portal {

namespace {
constexpr char kTopicForwarderDiagnosticTaskName[] = "topic_forwarder";
/// @brief Decoded frames buffered per inbound video track. When encoding falls
/// behind, the stream drops the oldest frame instead of growing the queue.
constexpr std::size_t kInboundVideoStreamCapacity = 2U;
/// @brief How often inbound media tracks are paused or resumed to match ROS
/// subscribers. Bounds the extra delay before a new subscriber gets frames.
constexpr std::chrono::milliseconds kInboundMediaDemandInterval{500};
/// @brief Return whether topic statistics should be enabled for a subscription.
/// Never collect statistics about a statistics stream itself, which would
/// recursively generate more statistics messages for broad patterns such as
/// `.*`.
bool shouldEnableRosTopicStats(const std::string& topic_name, const std::vector<std::regex>& patterns) {
  return !utils::isRosTopicStatisticsTopic(topic_name) && utils::matchesAnyPattern(topic_name, patterns);
}
} // namespace

TopicForwarder::RemoteDataTrackDescriptor TopicForwarder::createRemoteDataTrackDescriptor(
    std::shared_ptr<livekit::RemoteDataTrack> track) {
  const auto& info = track->info();
  return {
      info.sid,
      info.name,
      track->publisherIdentity(),
      info.schema,
      info.frame_encoding,
      [track =
           std::move(track)]() -> livekit::Result<std::shared_ptr<TopicForwarder::RemoteDataTrackStream>, std::string> {
        const auto subscribe_result = track->subscribe();
        if (!subscribe_result) {
          const auto& error = subscribe_result.error();
          return livekit::Result<std::shared_ptr<TopicForwarder::RemoteDataTrackStream>, std::string>::failure(
              "code=" + std::to_string(static_cast<std::uint32_t>(error.code)) + " message=" + error.message);
        }

        const auto& livekit_stream = subscribe_result.value();
        auto stream = std::make_shared<TopicForwarder::RemoteDataTrackStream>();
        // Forward read() to the underlying LiveKit stream.
        stream->read = [livekit_stream](livekit::DataTrackFrame& frame) { return livekit_stream->read(frame); };
        // Forward close() to tear down the LiveKit stream.
        stream->close = [livekit_stream]() { livekit_stream->close(); };
        // Map terminalError() into our optional string representation.
        stream->terminal_error = [livekit_stream]() -> std::optional<std::string> {
          const auto terminal_error = livekit_stream->terminalError();
          if (!terminal_error) {
            return std::nullopt;
          }
          return "code=" + std::to_string(static_cast<std::uint32_t>(terminal_error->code)) +
                 " message=" + terminal_error->message;
        };
        return livekit::Result<std::shared_ptr<TopicForwarder::RemoteDataTrackStream>, std::string>::success(
            std::move(stream));
      },
  };
}

TopicForwarder::TopicForwarder(Options options, NodeInterfaces node_interfaces, LiveKitMethods livekit_methods,
                               diagnostics::DiagnosticsManagerFns diagnostics)
    : options_(std::move(options)),
      node_interfaces_(std::move(node_interfaces)),
      schema_manager_(std::move(livekit_methods.schema)),
      livekit_methods_(std::move(livekit_methods)),
      diagnostics_(std::move(diagnostics)),
      logger_(rclcpp::get_logger("topic_forwarder")) {
  if (!node_interfaces_.node_base || !node_interfaces_.node_clock || !node_interfaces_.node_logging ||
      !node_interfaces_.node_parameters || !node_interfaces_.node_timers || !node_interfaces_.node_topics ||
      !node_interfaces_.node_graph) {
    throw std::invalid_argument("TopicForwarder requires all ROS node interfaces");
  }

  if (!livekit_methods_.is_room_available || !livekit_methods_.publish_data_track ||
      !livekit_methods_.publish_video_track) {
    throw std::invalid_argument("TopicForwarder requires fully populated LiveKitMethods");
  }

  if (!diagnostics_.add || !diagnostics_.remove) {
    throw std::invalid_argument("TopicForwarder requires fully populated DiagnosticsManagerFns");
  }

  logger_ = node_interfaces_.node_logging->get_logger().get_child("topic_forwarder");
  clock_ = node_interfaces_.node_clock->get_clock();
  callback_group_ = node_interfaces_.node_base->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  audio_callback_group_ =
      node_interfaces_.node_base->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  diagnostics_.add(kTopicForwarderDiagnosticTaskName,
                   [this](diagnostic_updater::DiagnosticStatusWrapper& status) { populateStatus(status); });
  if (!options_.incoming_media_topics.empty()) {
    media_demand_timer_ = rclcpp::create_wall_timer(
        kInboundMediaDemandInterval,
        [this]() {
          updateInboundVideoDemand();
          updateInboundAudioDemand();
        },
        callback_group_, node_interfaces_.node_base.get(), node_interfaces_.node_timers.get());
  }

  if (options_.measure_latency) {
    setupLatencyMeasurement();
  }
}

TopicForwarder::~TopicForwarder() {
  diagnostics_.remove(kTopicForwarderDiagnosticTaskName);
  if (media_demand_timer_) {
    media_demand_timer_->cancel();
  }
  stopAllInboundDataTracks();
  stopAllInboundVideoTracks();
  stopAudioTracks();
  const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
  subscriptions_.clear();
  data_topic_states_.clear();
  image_topic_states_.clear();
}

bool TopicForwarder::needsGraphDiscovery() const { return !options_.outgoing_topic_patterns.empty(); }

void TopicForwarder::reconcileTopics(const TopicNamesAndTypes& topic_names_and_types) {
  const auto now = std::chrono::steady_clock::now();
  {
    const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
    for (auto& [topic_name, subscription] : subscriptions_) {
      if (options_.measure_latency && topic_name == kLatencyTimestampTopic) {
        continue;
      }
      if (!subscription.handle || outbound_audio_tracks_.count(topic_name) != 0U) {
        continue;
      }
      if (subscription.handle->get_publisher_count() == 0U) {
        if (!subscription.publishers_absent_since.has_value()) {
          subscription.publishers_absent_since = now;
        }
      } else {
        subscription.publishers_absent_since.reset();
      }
    }
  }

  for (const auto& [topic_name, topic_types] : topic_names_and_types) {
    // The latency probe topics are handled by the dedicated typed path in
    // setupLatencyMeasurement()/handleInboundLatencyTrack(); never let the
    // generic forwarder pick them up (which would double-forward or loop).
    if (options_.measure_latency && (topic_name == kLatencyTimestampTopic || topic_name == kLatencyTimestampRxTopic)) {
      continue;
    }

    {
      const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
      if (subscriptions_.count(topic_name) > 0) {
        continue;
      }
    }

    if (!utils::matchesAnyPattern(topic_name, options_.outgoing_topic_patterns) ||
        utils::isRmwBufferTopic(topic_name)) {
      continue;
    }

    if (topic_types.empty()) {
      continue;
    }

    const auto& topic_type = topic_types.front();
    if (isAudioMessageType(topic_type)) {
      // refreshAudioPublishers subscribes only to external sources, so it ignores the Portal's own inbound publisher.
      const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
      if (outbound_audio_topics_.insert(topic_name).second) {
        RCLCPP_INFO(logger_, "Discovered matching audio topic: '%s' [%s]", topic_name.c_str(), topic_type.c_str());
      }
      continue;
    }
    RCLCPP_INFO(logger_, "Discovered matching topic: '%s' [%s]", topic_name.c_str(), topic_type.c_str());
    createSubscriber(topic_name, topic_type);
  }
  refreshAudioPublishers();
}

bool TopicForwarder::reapExpiredSubscriptions() {
  refreshAudioPublishers();
  const auto now = std::chrono::steady_clock::now();
  bool removed = false;
  std::vector<std::shared_ptr<OutboundAudioTrack>> removed_audio;
  std::unique_lock<std::mutex> lock(outbound_topics_mutex_);
  for (auto it = subscriptions_.begin(); it != subscriptions_.end();) {
    auto& subscription = it->second;
    if (!subscription.publishers_absent_since.has_value()) {
      ++it;
      continue;
    }
    if (outbound_audio_tracks_.count(it->first) == 0U && subscription.handle &&
        subscription.handle->get_publisher_count() > 0U) {
      subscription.publishers_absent_since.reset();
      ++it;
      continue;
    }
    if ((now - *subscription.publishers_absent_since) < options_.inactive_subscription_grace) {
      ++it;
      continue;
    }

    const auto topic_name = it->first;
    data_topic_states_.erase(topic_name);
    image_topic_states_.erase(topic_name);
    if (auto audio = outbound_audio_tracks_.extract(topic_name); !audio.empty()) {
      removed_audio.push_back(std::move(audio.mapped()));
    }
    it = subscriptions_.erase(it);
    removed = true;
    RCLCPP_INFO(logger_, "Removed inactive subscription for '%s'", topic_name.c_str());
  }
  lock.unlock();
  for (const auto& track : removed_audio) {
    track->stop();
  }
  return removed;
}

std::optional<std::chrono::steady_clock::time_point> TopicForwarder::nextExpiryDeadline() const {
  std::optional<std::chrono::steady_clock::time_point> earliest;
  const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
  for (const auto& [topic_name, subscription] : subscriptions_) {
    (void)topic_name;
    if (!subscription.publishers_absent_since.has_value()) {
      continue;
    }
    const auto deadline = *subscription.publishers_absent_since + options_.inactive_subscription_grace;
    if (!earliest.has_value() || deadline < *earliest) {
      earliest = deadline;
    }
  }
  return earliest;
}

void TopicForwarder::createSubscriber(const std::string& topic_name, const std::string& topic_type) {
  if (topic_type == kImageMsgType) {
    createImageSubscriber(topic_name);
  } else if (topic_type == kCompressedImageMsgType) {
    createCompressedImageSubscriber(topic_name);
  } else {
    createDataSubscriber(topic_name, topic_type);
  }
}

void TopicForwarder::createDataSubscriber(const std::string& topic_name, const std::string& topic_type) {
  const auto qos = determineQoS(topic_name);

  auto callback = [this, topic_name, topic_type](const std::shared_ptr<rclcpp::SerializedMessage>& msg,
                                                 const rclcpp::MessageInfo& message_info) {
    if (isInboundPublication(message_info) || !livekit_methods_.is_room_available()) {
      return;
    }

    auto& rcl_msg = msg->get_rcl_serialized_message();

    std::shared_ptr<DataTrackWriter> writer;
    OutboundEncoding encoding = OutboundEncoding::Ros2Msg;
    {
      const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
      const auto state_it = data_topic_states_.find(topic_name);
      if (state_it == data_topic_states_.end()) {
        return;
      }
      auto& state = state_it->second;

      // Rate cap: mirror ros-tooling/topic_tools `throttle messages`. A sample
      // is forwarded only once at least one period has elapsed since the last
      // forwarded sample; samples arriving sooner are dropped on arrival.
      if (state.max_rate_hz.has_value()) {
        const auto now = clock_->now();
        if (state.last_forward_time.has_value()) {
          // Reset the window on a backward clock jump (e.g. a sim-time reset) so
          // the cap does not stall until the old timestamp is reached again.
          if (*state.last_forward_time > now) {
            RCLCPP_WARN(logger_, "Detected jump back in time for '%s'; resetting rate-cap window", topic_name.c_str());
            state.last_forward_time = now;
          }
          if ((now - *state.last_forward_time) < *state.min_period) {
            return;
          }
        }
        state.last_forward_time = now;
      }

      if (!ensureWriterLocked(topic_name, topic_type, state)) {
        return;
      }
      writer = state.writer;
      encoding = state.encoding;
    }

    livekit::Result<void, std::string> push_result = livekit::Result<void, std::string>::success();
    if (encoding == OutboundEncoding::JsonSchema) {
      std::string error;
      const auto json = introspection::jsonFromSerializedMessage(topic_type, *msg, error);
      if (!json) {
        diagnostic_state_.outbound_failures.fetch_add(1, std::memory_order_relaxed);
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Dropping frame for '%s'; JSON conversion failed: %s",
                             topic_name.c_str(), error.c_str());
        return;
      }
      push_result = writer->try_push(reinterpret_cast<const std::uint8_t*>(json->data()), json->size());
    } else {
      push_result = writer->try_push(rcl_msg.buffer, rcl_msg.buffer_length);
    }

    if (!push_result) {
      diagnostic_state_.outbound_failures.fetch_add(1, std::memory_order_relaxed);
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Failed to push data frame for '%s': %s", topic_name.c_str(),
                           push_result.error().c_str());
    }
  };

  const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
  if (subscriptions_.count(topic_name) > 0) {
    return;
  }

  DataTopicState state{};
  if (const auto rate_it = options_.outbound_rate_limits.find(topic_name);
      rate_it != options_.outbound_rate_limits.end() && rate_it->second > 0.0) {
    state.max_rate_hz = rate_it->second;
    state.min_period = rclcpp::Duration::from_seconds(1.0 / rate_it->second);
    RCLCPP_INFO(logger_, "Outbound topic '%s' rate-capped at %.3g Hz", topic_name.c_str(), rate_it->second);
  }
  if (const auto enc_it = options_.outbound_encodings.find(topic_name); enc_it != options_.outbound_encodings.end()) {
    state.encoding = enc_it->second;
  }
  const auto encoding = state.encoding;
  data_topic_states_[topic_name] = std::move(state);

  try {
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = callback_group_;
    if (shouldEnableRosTopicStats(topic_name, options_.ros_topic_stats_topic_patterns)) {
      sub_options.topic_stats_options.state = rclcpp::TopicStatisticsState::Enable;
      sub_options.topic_stats_options.publish_topic = utils::rosTopicStatisticsTopic(topic_name);
      RCLCPP_INFO(logger_, "Enabled ROS 2 topic statistics for data topic '%s' on '%s'", topic_name.c_str(),
                  sub_options.topic_stats_options.publish_topic.c_str());
    }
    auto subscription = utils::createGenericSubscription(node_interfaces_.node_parameters, node_interfaces_.node_topics,
                                                         node_interfaces_.node_timers, topic_name, topic_type, qos,
                                                         std::move(callback), sub_options);
    subscriptions_[topic_name] = OutboundSubscription{std::move(subscription), std::nullopt};
  } catch (const std::exception& e) {
    data_topic_states_.erase(topic_name);
    diagnostic_state_.outbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_ERROR(logger_, "Failed to create generic subscription for '%s' [%s]: %s", topic_name.c_str(),
                 topic_type.c_str(), e.what());
    return;
  } catch (...) {
    data_topic_states_.erase(topic_name);
    diagnostic_state_.outbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_ERROR(logger_, "Unknown exception creating generic subscription for '%s' [%s]", topic_name.c_str(),
                 topic_type.c_str());
    return;
  }

  const char* encoding_label = encoding == OutboundEncoding::JsonSchema ? "JSON (requested jsonschema)"
                               : encoding == OutboundEncoding::Ros2Idl  ? "CDR (requested ros2idl)"
                                                                        : "CDR (requested ros2msg)";
  RCLCPP_INFO(logger_, "Subscribed to ROS topic '%s' [%s] (%s)", topic_name.c_str(), topic_type.c_str(),
              encoding_label);
}

bool TopicForwarder::ensureWriterLocked(const std::string& topic_name, const std::string& topic_type,
                                        DataTopicState& state) {
  if (state.writer) {
    return true;
  }

  if (!livekit_methods_.is_room_available()) {
    return false;
  }

  const auto schema_result = schema_manager_.ensureSchemaDefined(topic_type, state.encoding);
  if (!schema_result) {
    return false;
  }

  const auto writer_result = livekit_methods_.publish_data_track(topic_name, schema_result.value());
  if (!writer_result) {
    RCLCPP_ERROR(logger_, "Failed to publish LiveKit data track for '%s': %s", topic_name.c_str(),
                 writer_result.error().c_str());
    return false;
  }

  state.writer = writer_result.value();
  if (!state.writer || !state.writer->try_push) {
    RCLCPP_ERROR(logger_, "publish_data_track('%s') returned an invalid writer", topic_name.c_str());
    state.writer.reset();
    return false;
  }

  RCLCPP_INFO(logger_, "Created LiveKit data track '%s'", topic_name.c_str());
  return true;
}

std::shared_ptr<TopicForwarder::ImageTopicState> TopicForwarder::findImageTopicState(const std::string& topic_name) {
  const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
  const auto state_it = image_topic_states_.find(topic_name);
  return state_it == image_topic_states_.end() ? nullptr : state_it->second;
}

bool TopicForwarder::ensureVideoSinkLocked(ImageTopicState& state, const std::string& topic_name, const int width,
                                           const int height, const std::string& source_format) {
  if (!state.sink) {
    const auto sink_result = livekit_methods_.publish_video_track(state.track_name, width, height);
    if (!sink_result) {
      RCLCPP_ERROR(logger_, "Failed to create LiveKit video track '%s' for '%s': %s", state.track_name.c_str(),
                   topic_name.c_str(), sink_result.error().c_str());
      return false;
    }

    state.sink = sink_result.value();
    if (!state.sink || !state.sink->capture_frame) {
      RCLCPP_ERROR(logger_, "publish_video_track('%s') returned an invalid sink", state.track_name.c_str());
      state.sink.reset();
      return false;
    }

    RCLCPP_INFO(logger_, "Created LiveKit video track '%s' from '%s' (%dx%d, %s)", state.track_name.c_str(),
                topic_name.c_str(), width, height, source_format.c_str());
  }

  if (state.sink->width != width || state.sink->height != height) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000,
                         "Skipping frame for '%s' because image size changed from %dx%d to %dx%d after the track "
                         "was published",
                         topic_name.c_str(), state.sink->width, state.sink->height, width, height);
    return false;
  }
  return true;
}

TopicForwarder::VideoFrameStamp TopicForwarder::makeVideoFrameStamp(const std_msgs::msg::Header& header,
                                                                    const std::string& topic_name) {
  VideoFrameStamp frame_stamp;
  frame_stamp.timestamp_us =
      static_cast<std::int64_t>(header.stamp.sec) * 1'000'000 + static_cast<std::int64_t>(header.stamp.nanosec) / 1'000;
  if (header.frame_id.size() <= utils::kMaxFrameIdUserDataLength) {
    frame_stamp.frame_id = header.frame_id;
  } else {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000,
                         "Not sending frame_id for '%s' because it is longer than %zu bytes; receivers will use a "
                         "fallback frame_id",
                         topic_name.c_str(), utils::kMaxFrameIdUserDataLength);
  }
  return frame_stamp;
}

template <typename MessageT, typename CallbackT>
void TopicForwarder::subscribeVideoTopic(const std::string& topic_name, const char* topic_type, const bool compressed,
                                         CallbackT&& callback) {
  const auto qos = determineQoS(topic_name);

  const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
  if (subscriptions_.count(topic_name) > 0) {
    return;
  }

  auto state = std::make_shared<ImageTopicState>();
  state->track_name = topic_name;
  if (compressed) {
    state->jpeg_decoder = std::make_unique<utils::JpegDecoder>();
  }
  image_topic_states_[topic_name] = state;

  try {
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = callback_group_;
    if (shouldEnableRosTopicStats(topic_name, options_.ros_topic_stats_topic_patterns)) {
      sub_options.topic_stats_options.state = rclcpp::TopicStatisticsState::Enable;
      sub_options.topic_stats_options.publish_topic = utils::rosTopicStatisticsTopic(topic_name);
      RCLCPP_INFO(logger_, "Enabled ROS 2 topic statistics for image topic '%s' on '%s'", topic_name.c_str(),
                  sub_options.topic_stats_options.publish_topic.c_str());
    }
    auto subscription =
        rclcpp::create_subscription<MessageT>(node_interfaces_.node_parameters, node_interfaces_.node_topics,
                                              topic_name, qos, std::forward<CallbackT>(callback), sub_options);
    subscriptions_[topic_name] = OutboundSubscription{std::move(subscription), std::nullopt};
  } catch (const std::exception& e) {
    image_topic_states_.erase(topic_name);
    diagnostic_state_.outbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_ERROR(logger_, "Failed to create ROS image subscription for '%s' [%s]: %s", topic_name.c_str(), topic_type,
                 e.what());
    return;
  }

  RCLCPP_INFO(logger_, "Subscribed to ROS image topic '%s' [%s] for LiveKit video track '%s'", topic_name.c_str(),
              topic_type, state->track_name.c_str());
}

void TopicForwarder::createImageSubscriber(const std::string& topic_name) {
  // Exclusive ownership lets the frame builder move packed pixels into LiveKit.
  auto callback = [this, topic_name](sensor_msgs::msg::Image::UniquePtr msg, const rclcpp::MessageInfo& message_info) {
#ifdef BUILD_TESTING
    if (auto* observer = test::message_observer.load(std::memory_order_acquire)) {
      observer->imageReceived(*msg, message_info);
    }
#endif
    if (isInboundPublication(message_info) || !livekit_methods_.is_room_available()) {
      return;
    }
    const auto state = findImageTopicState(topic_name);
    if (!state) {
      return;
    }
    const std::lock_guard<std::mutex> state_lock(state->mutex);
    if (!ensureVideoSinkLocked(*state, topic_name, static_cast<int>(msg->width), static_cast<int>(msg->height),
                               msg->encoding)) {
      return;
    }

    const auto frame_stamp = makeVideoFrameStamp(msg->header, topic_name);
    const auto* frame = state->frame_builder.build(std::move(*msg));
    if (frame == nullptr) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000,
                           "Skipping image on topic '%s': encoding '%s' is unsupported or the %zu-byte buffer does "
                           "not match %ux%u with step %u",
                           topic_name.c_str(), msg->encoding.c_str(), msg->data.size(), msg->width, msg->height,
                           msg->step);
      return;
    }
    // state keeps the builder alive; state_lock prevents buffer reuse until
    // synchronous capture returns. LiveKit reads the pixels during this call.
    state->sink->capture_frame(*frame, frame_stamp);
  };
  subscribeVideoTopic<sensor_msgs::msg::Image>(topic_name, kImageMsgType, false, std::move(callback));
}

void TopicForwarder::createCompressedImageSubscriber(const std::string& topic_name) {
  auto callback = [this, topic_name](const sensor_msgs::msg::CompressedImage::ConstSharedPtr& msg,
                                     const rclcpp::MessageInfo& message_info) {
    if (isInboundPublication(message_info) || !livekit_methods_.is_room_available()) {
      return;
    }
    if (!utils::isJpegFormat(msg->format)) {
      diagnostic_state_.outbound_failures.fetch_add(1, std::memory_order_relaxed);
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000,
                           "Skipping compressed image on '%s': format '%s' is not JPEG, the only supported format",
                           topic_name.c_str(), msg->format.c_str());
      return;
    }
    const auto state = findImageTopicState(topic_name);
    if (!state || !state->jpeg_decoder) {
      return;
    }
    const std::lock_guard<std::mutex> state_lock(state->mutex);

    // Decode first: the JPEG header is the only source of the frame size.
    const auto* frame = state->jpeg_decoder->decode(msg->data.data(), msg->data.size());
    if (frame == nullptr) {
      diagnostic_state_.outbound_failures.fetch_add(1, std::memory_order_relaxed);
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Dropping compressed image on '%s': JPEG decode failed: %s",
                           topic_name.c_str(), state->jpeg_decoder->lastError().c_str());
      return;
    }
    if (!ensureVideoSinkLocked(*state, topic_name, frame->width(), frame->height(), msg->format)) {
      return;
    }
    state->sink->capture_frame(*frame, makeVideoFrameStamp(msg->header, topic_name));
  };
  subscribeVideoTopic<sensor_msgs::msg::CompressedImage>(topic_name, kCompressedImageMsgType, true,
                                                         std::move(callback));
}

void TopicForwarder::onDataTrackPublished(std::shared_ptr<livekit::RemoteDataTrack> track) {
  if (!track) {
    RCLCPP_WARN(logger_, "Ignoring null LiveKit data track");
    return;
  }

  onDataTrackPublished(createRemoteDataTrackDescriptor(std::move(track)));
}

void TopicForwarder::onDataTrackPublished(RemoteDataTrackDescriptor descriptor) {
  if (descriptor.sid.empty()) {
    RCLCPP_WARN(logger_, "Ignoring LiveKit data track with empty SID");
    return;
  }

  const auto normalized_track_name = utils::normalizeTrackTopicName(descriptor.track_name);
  if (!normalized_track_name.has_value()) {
    RCLCPP_WARN(logger_, "Ignoring LiveKit data track from '%s' because the track name is empty",
                descriptor.publisher_identity.c_str());
    return;
  }

  // Route the typed latency probe track to its dedicated handler before the
  // generic pattern/type resolution (its ROS type is fixed and its republish
  // topic need not exist in the graph yet).
  if (options_.measure_latency) {
    static const auto latency_track = utils::normalizeTrackTopicName(kLatencyTimestampTopic);
    if (latency_track.has_value() && *normalized_track_name == *latency_track) {
      handleInboundLatencyTrack(descriptor);
      return;
    }
  }

  if (!isIncomingTopicAllowed(*normalized_track_name)) {
    diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000,
                         "Ignoring LiveKit data track '%s' from '%s' because it does not match "
                         "any incoming topic patterns",
                         descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
    return;
  }

  const auto topic_type = resolveInboundRosTopicType(descriptor.track_name, descriptor.schema);
  if (!topic_type) {
    diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN(logger_,
                "Ignoring LiveKit data track '%s' from '%s' because neither its schema "
                "nor the ROS graph resolved its ROS message type",
                descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
    return;
  }

  if (!schema_manager_.validateInboundSchema({
          descriptor.track_name,
          descriptor.publisher_identity,
          *topic_type,
          descriptor.schema,
          descriptor.frame_encoding,
      })) {
    // Return to prevent creating a publisher for the track due to invalid schema
    return;
  }

  const bool preserve_id = utils::matchesAnyPattern(*normalized_track_name, options_.preserve_id_topic_patterns);
  const auto ros_topic_name = preserve_id
                                  ? utils::liveKitToRosTopicName(descriptor.publisher_identity, descriptor.track_name)
                                  : utils::liveKitToRosTopicName(descriptor.track_name);
  if (ros_topic_name && isReservedAudioTopic(*ros_topic_name)) {
    RCLCPP_WARN(logger_, "Ignoring LiveKit data track '%s' from '%s' because an audio track already owns %s",
                descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(), ros_topic_name->c_str());
    return;
  }
  if (!ros_topic_name) {
    diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN(logger_,
                "Ignoring LiveKit data track '%s' from '%s' because ROS topic name "
                "resolution failed",
                descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
    return;
  }

  if (!descriptor.subscribe) {
    RCLCPP_ERROR(logger_,
                 "Ignoring LiveKit data track '%s' from '%s' because subscribe callback "
                 "is unset",
                 descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
    return;
  }

  if (!descriptor.frame_encoding.has_value()) {
    RCLCPP_ERROR(logger_, "Ignoring LiveKit data track '%s' from '%s' because frame encoding is unset",
                 descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
    return;
  }

  std::shared_ptr<InboundDataTrackState> state;
  {
    const std::lock_guard<std::mutex> lock(inbound_data_track_states_mutex_);
    if (inbound_data_track_states_.count(descriptor.sid) > 0) {
      return;
    }

    state = std::make_shared<InboundDataTrackState>();
    state->sid = descriptor.sid;
    state->track_name = descriptor.track_name;
    state->publisher_identity = descriptor.publisher_identity;
    state->ros_topic_name = *ros_topic_name;
    state->ros_topic_type = *topic_type;
    state->frame_encoding = *descriptor.frame_encoding;

    try {
      state->publisher =
          rclcpp::create_generic_publisher(node_interfaces_.node_topics, *ros_topic_name, *topic_type, rclcpp::QoS(10));
    } catch (const std::exception& e) {
      RCLCPP_ERROR(logger_,
                   "Failed to create ROS publisher for LiveKit data track '%s' from "
                   "'%s': %s",
                   descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(), e.what());
      return;
    }

    if (!state->publisher) {
      RCLCPP_ERROR(logger_,
                   "Failed to create ROS publisher for LiveKit data track '%s' from "
                   "'%s': publisher handle is invalid",
                   descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
      return;
    }

    const auto subscribe_result = descriptor.subscribe();
    if (!subscribe_result) {
      RCLCPP_ERROR(logger_, "Failed to subscribe to LiveKit data track '%s' from '%s': %s",
                   descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(),
                   subscribe_result.error().c_str());
      return;
    }

    state->stream = subscribe_result.value();
    if (!state->stream || !state->stream->read || !state->stream->close) {
      RCLCPP_ERROR(logger_,
                   "Failed to subscribe to LiveKit data track '%s' from '%s': stream "
                   "handle is invalid",
                   descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
      return;
    }

    inbound_data_track_states_[descriptor.sid] = state;
  }

  RCLCPP_INFO(logger_,
              "Subscribed to LiveKit data track '%s' from '%s'; publishing ROS topic "
              "'%s' [%s]",
              descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(), ros_topic_name->c_str(),
              state->ros_topic_type.c_str());

  try {
    state->thread = std::thread(&TopicForwarder::readInboundDataTrack, this, state);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger_,
                 "Failed to start inbound data track reader thread for '%s' from '%s': "
                 "%s",
                 descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(), e.what());
    state->stop.store(true);
    if (state->stream && state->stream->close) {
      state->stream->close();
    }
    {
      const std::lock_guard<std::mutex> lock(inbound_data_track_states_mutex_);
      inbound_data_track_states_.erase(descriptor.sid);
    }
  }
}

void TopicForwarder::onDataTrackUnpublished(const std::string& sid) {
  std::shared_ptr<InboundDataTrackState> state;
  {
    const std::lock_guard<std::mutex> lock(inbound_data_track_states_mutex_);
    const auto it = inbound_data_track_states_.find(sid);
    if (it == inbound_data_track_states_.end()) {
      return;
    }
    state = it->second;
    inbound_data_track_states_.erase(it);
  }

  state->stop.store(true);
  if (state->stream && state->stream->close) {
    state->stream->close();
  }
  if (state->thread.joinable()) {
    state->thread.join();
  }

  RCLCPP_INFO(logger_, "Stopped LiveKit-to-ROS data track '%s' from '%s' on ROS topic '%s'", state->track_name.c_str(),
              state->publisher_identity.c_str(), state->ros_topic_name.c_str());
}

TopicForwarder::RemoteVideoTrackDescriptor TopicForwarder::createRemoteVideoTrackDescriptor(
    std::shared_ptr<livekit::Track> track, const std::string& publisher_identity,
    std::shared_ptr<livekit::RemoteTrackPublication> publication) {
  RemoteVideoTrackDescriptor descriptor;
  if (publication) {
    // A disabled track stays subscribed, but the server stops forwarding it, so
    // this side neither receives nor decodes it.
    descriptor.set_enabled = [publication = std::move(publication)](const bool enabled) {
      try {
        return publication->setEnabled(enabled);
      } catch (const std::exception&) {
        return false;
      }
    };
  }
  descriptor.sid = track->sid();
  descriptor.track_name = track->name();
  descriptor.publisher_identity = publisher_identity;
  descriptor.subscribe =
      [track = std::move(track)]() -> livekit::Result<std::shared_ptr<InboundVideoTrack::Stream>, std::string> {
    using SubscribeResult = livekit::Result<std::shared_ptr<InboundVideoTrack::Stream>, std::string>;
    std::shared_ptr<livekit::VideoStream> video_stream;
    try {
      // I420 is the decoder's native layout, so the stream does not convert
      // and the JPEG encoder reads the planes directly.
      video_stream = livekit::VideoStream::fromTrack(
          track, livekit::VideoStream::Options{kInboundVideoStreamCapacity, livekit::VideoBufferType::I420});
    } catch (const std::exception& e) {
      return SubscribeResult::failure(e.what());
    }
    if (!video_stream) {
      return SubscribeResult::failure("VideoStream::fromTrack returned null");
    }
    auto stream = std::make_shared<InboundVideoTrack::Stream>();
    stream->read = [video_stream](livekit::VideoFrameEvent& event) { return video_stream->read(event); };
    stream->close = [video_stream]() { video_stream->close(); };
    return SubscribeResult::success(std::move(stream));
  };
  return descriptor;
}

bool TopicForwarder::onVideoTrackSubscribed(const std::shared_ptr<livekit::Track>& track,
                                            const std::string& publisher_identity,
                                            const std::shared_ptr<livekit::RemoteTrackPublication>& publication) {
  if (!track) {
    RCLCPP_WARN(logger_, "Ignoring null LiveKit video track");
    return false;
  }
  return onVideoTrackSubscribed(createRemoteVideoTrackDescriptor(track, publisher_identity, publication));
}

void TopicForwarder::updateInboundVideoDemand() {
  std::vector<std::shared_ptr<InboundVideoTrack>> tracks;
  {
    const std::lock_guard<std::mutex> lock(inbound_video_tracks_mutex_);
    tracks.reserve(inbound_video_tracks_.size());
    for (const auto& [sid, track] : inbound_video_tracks_) {
      tracks.push_back(track);
    }
  }
  // Pausing is a blocking SDK request, so it runs outside the lock.
  for (const auto& track : tracks) {
    track->updateDemand();
  }
}

std::optional<std::string> TopicForwarder::resolveInboundVideoTopic(const RemoteVideoTrackDescriptor& descriptor) {
  const auto normalized_track_name = utils::normalizeTrackTopicName(descriptor.track_name);
  if (!normalized_track_name.has_value()) {
    return std::nullopt;
  }
  const auto topic_it = options_.incoming_media_topics.find(*normalized_track_name);
  if (topic_it == options_.incoming_media_topics.end()) {
    RCLCPP_INFO(logger_,
                "Ignoring LiveKit video track '%s' from '%s' because no inbound topic entry has this exact name",
                descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
    return std::nullopt;
  }

  auto ros_topic_name = topic_it->second.preserve_id
                            ? utils::liveKitToRosTopicName(descriptor.publisher_identity, descriptor.track_name)
                            : utils::liveKitToRosTopicName(descriptor.track_name);
  if (!ros_topic_name) {
    diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN(logger_, "Ignoring LiveKit video track '%s' from '%s' because ROS topic name resolution failed",
                descriptor.track_name.c_str(), descriptor.publisher_identity.c_str());
    return std::nullopt;
  }
  return ros_topic_name;
}

bool TopicForwarder::onVideoTrackSubscribed(const RemoteVideoTrackDescriptor& descriptor) {
  if (descriptor.sid.empty() || !descriptor.subscribe) {
    RCLCPP_WARN(logger_, "Ignoring LiveKit video track '%s' with an empty SID or no subscribe hook",
                descriptor.track_name.c_str());
    return false;
  }

  const auto ros_topic_name = resolveInboundVideoTopic(descriptor);
  if (!ros_topic_name) {
    return false;
  }
  if (isReservedAudioTopic(*ros_topic_name)) {
    RCLCPP_WARN(logger_, "Ignoring LiveKit video track '%s' from '%s' because an audio track already owns %s",
                descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(), ros_topic_name->c_str());
    return false;
  }

  const std::lock_guard<std::mutex> lock(inbound_video_tracks_mutex_);
  if (inbound_video_tracks_.count(descriptor.sid) > 0) {
    return true;
  }

  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher;
  std::vector<std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>> buffer_writer_gids;
  try {
    const auto qos = utils::matchesAnyPattern(*ros_topic_name, options_.best_effort_qos_topic_patterns)
                         ? rclcpp::QoS(rclcpp::SensorDataQoS())
                         : rclcpp::QoS(10);
    // The buffer writer reports no node name, so the writers that appear with
    // the new publisher identify it for echo suppression.
    const auto buffer_topic_name = *ros_topic_name + utils::kRmwCpuBufferTopicSuffix;
    const auto buffer_writers_before = node_interfaces_.node_graph->get_publishers_info_by_topic(buffer_topic_name);
    publisher = rclcpp::create_publisher<sensor_msgs::msg::CompressedImage>(
        node_interfaces_.node_parameters, node_interfaces_.node_topics, *ros_topic_name, qos);
    buffer_writer_gids = utils::newEndpointGids(
        buffer_writers_before, node_interfaces_.node_graph->get_publishers_info_by_topic(buffer_topic_name));
  } catch (const std::exception& e) {
    diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_ERROR(logger_, "Failed to create ROS publisher '%s' for LiveKit video track '%s' from '%s': %s",
                 ros_topic_name->c_str(), descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(),
                 e.what());
    return false;
  }

  const auto subscribe_result = descriptor.subscribe();
  if (!subscribe_result || !subscribe_result.value() || !subscribe_result.value()->read ||
      !subscribe_result.value()->close) {
    diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_ERROR(logger_, "Failed to open a frame stream for LiveKit video track '%s' from '%s': %s",
                 descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(),
                 subscribe_result ? "stream handle is invalid" : subscribe_result.error().c_str());
    return false;
  }

  InboundVideoTrack::Options track_options;
  track_options.sid = descriptor.sid;
  track_options.track_name = descriptor.track_name;
  track_options.publisher_identity = descriptor.publisher_identity;
  track_options.ros_topic_name = *ros_topic_name;
  // ROS frame_ids conventionally have no leading slash.
  const auto& track_name = descriptor.track_name;
  track_options.fallback_frame_id = track_name.front() == '/' ? track_name.substr(1) : track_name;
  auto& track = inbound_video_tracks_[descriptor.sid];
  track_options.set_enabled = descriptor.set_enabled;
  track_options.buffer_writer_gids = std::move(buffer_writer_gids);
  track = std::make_shared<InboundVideoTrack>(std::move(track_options), subscribe_result.value(), std::move(publisher),
                                              clock_, logger_, livekit_methods_.is_room_available,
                                              diagnostic_state_.inbound_video);
  // Register before start so echo suppression covers the first published frame.
  if (!track->start()) {
    diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
    inbound_video_tracks_.erase(descriptor.sid);
    return false;
  }

  RCLCPP_INFO(logger_, "Subscribed to LiveKit video track '%s' from '%s'; publishing ROS topic '%s' [%s]",
              descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(), ros_topic_name->c_str(),
              "sensor_msgs/msg/CompressedImage");
  return true;
}

void TopicForwarder::onVideoTrackUnsubscribed(const std::string& sid) {
  std::shared_ptr<InboundVideoTrack> track;
  {
    const std::lock_guard<std::mutex> lock(inbound_video_tracks_mutex_);
    const auto it = inbound_video_tracks_.find(sid);
    if (it == inbound_video_tracks_.end()) {
      return;
    }
    track = std::move(it->second);
    inbound_video_tracks_.erase(it);
  }

  // Join outside the lock: the reader may be inside publish(), and outbound
  // callbacks take the lock in isInboundPublication().
  track->stop();
  RCLCPP_INFO(logger_, "Stopped LiveKit-to-ROS video track '%s' from '%s' on ROS topic '%s'",
              track->options().track_name.c_str(), track->options().publisher_identity.c_str(),
              track->options().ros_topic_name.c_str());
}

bool TopicForwarder::isIncomingTopicAllowed(const std::string& topic_name) const {
  return utils::matchesAnyPattern(topic_name, options_.incoming_topic_patterns);
}

bool TopicForwarder::isInboundPublication(const rclcpp::MessageInfo& message_info) {
  const auto& publisher_gid = message_info.get_rmw_message_info().publisher_gid;
  if (isInboundAudioPublication(publisher_gid)) {
    return true;
  }
  {
    const std::lock_guard<std::mutex> lock(inbound_data_track_states_mutex_);
    const bool from_data_track =
        std::any_of(inbound_data_track_states_.begin(), inbound_data_track_states_.end(), [&](const auto& entry) {
          const auto& state = entry.second;
          return state && state->publisher && *state->publisher == publisher_gid;
        });
    if (from_data_track) {
      return true;
    }
  }
  const std::lock_guard<std::mutex> lock(inbound_video_tracks_mutex_);
  return std::any_of(inbound_video_tracks_.begin(), inbound_video_tracks_.end(),
                     [&](const auto& entry) { return entry.second && entry.second->ownsPublisher(publisher_gid); });
}

std::optional<std::string> TopicForwarder::resolveInboundRosTopicType(
    const std::string& track_name, const std::optional<livekit::DataTrackSchemaId>& schema) const {
  const auto normalized_track_name = utils::normalizeTrackTopicName(track_name);
  if (!normalized_track_name.has_value()) {
    return std::nullopt;
  }

  TopicGraphSnapshot topics;
  if (options_.topic_snapshot) {
    topics = options_.topic_snapshot();
  }
  if (!topics) {
    topics = std::make_shared<const TopicNamesAndTypes>(node_interfaces_.node_graph->get_topic_names_and_types());
  }

  const auto topic_it = topics->find(*normalized_track_name);
  if (topic_it == topics->end() || topic_it->second.empty()) {
    if (schema.has_value() && !schema->name.empty()) {
      RCLCPP_INFO(logger_,
                  "Inbound track '%s' has no local ROS endpoint yet; using advertised "
                  "schema type '%s' for exact local validation",
                  track_name.c_str(), schema->name.c_str());
      return schema->name;
    }
    return std::nullopt;
  }

  if (topic_it->second.size() > 1U) {
    if (schema.has_value() &&
        std::find(topic_it->second.begin(), topic_it->second.end(), schema->name) != topic_it->second.end()) {
      RCLCPP_WARN(logger_,
                  "Inbound track '%s' matched topic '%s' with multiple ROS types; using "
                  "advertised schema type '%s'.",
                  track_name.c_str(), normalized_track_name->c_str(), schema->name.c_str());
      return schema->name;
    }
    RCLCPP_WARN(logger_,
                "Inbound track '%s' matched topic '%s' with multiple ROS types; using "
                "first discovered type '%s'.",
                track_name.c_str(), normalized_track_name->c_str(), topic_it->second.front().c_str());
  }
  return topic_it->second.front();
}

rclcpp::QoS TopicForwarder::determineQoS(const std::string& topic_name) const {
  size_t depth = 0;
  size_t reliable_count = 0;
  size_t transient_local_count = 0;

  std::vector<rclcpp::TopicEndpointInfo> publisher_info;
  {
    publisher_info = node_interfaces_.node_graph->get_publishers_info_by_topic(topic_name);
  }

  for (const auto& publisher : publisher_info) {
    const auto& qos = publisher.qos_profile();

    if (qos.reliability() == rclcpp::ReliabilityPolicy::Reliable) {
      ++reliable_count;
    }
    if (qos.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
      ++transient_local_count;
    }

    const size_t pub_depth = std::max(static_cast<size_t>(1), qos.depth());
    depth += pub_depth;
  }

  depth = std::max(depth, options_.min_qos_depth);
  if (depth > options_.max_qos_depth) {
    RCLCPP_WARN(logger_,
                "Clamping history depth for topic '%s' to %zu (was %zu). Increase "
                "max_qos_depth if needed.",
                topic_name.c_str(), options_.max_qos_depth, depth);
    depth = options_.max_qos_depth;
  }

  rclcpp::QoS qos{rclcpp::KeepLast(depth)};

  if (utils::matchesAnyPattern(topic_name, options_.best_effort_qos_topic_patterns)) {
    qos.best_effort();
  } else if (!publisher_info.empty() && reliable_count == publisher_info.size()) {
    qos.reliable();
  } else {
    if (reliable_count > 0) {
      RCLCPP_WARN(logger_,
                  "Mixed reliability on topic '%s' (%zu/%zu reliable). Falling back to "
                  "BEST_EFFORT to connect to all publishers.",
                  topic_name.c_str(), reliable_count, publisher_info.size());
    }
    qos.best_effort();
  }

  if (!publisher_info.empty() && transient_local_count == publisher_info.size()) {
    qos.transient_local();
  } else {
    if (transient_local_count > 0) {
      RCLCPP_WARN(logger_,
                  "Mixed durability on topic '%s' (%zu/%zu transient_local). Falling "
                  "back to VOLATILE to connect to all publishers.",
                  topic_name.c_str(), transient_local_count, publisher_info.size());
    }
    qos.durability_volatile();
  }

  RCLCPP_INFO(logger_, "QoS for '%s': depth=%zu, reliability=%s, durability=%s (%zu publishers)", topic_name.c_str(),
              depth, qos.reliability() == rclcpp::ReliabilityPolicy::Reliable ? "RELIABLE" : "BEST_EFFORT",
              qos.durability() == rclcpp::DurabilityPolicy::TransientLocal ? "TRANSIENT_LOCAL" : "VOLATILE",
              publisher_info.size());

  return qos;
}

void TopicForwarder::readInboundDataTrack(const std::shared_ptr<InboundDataTrackState>& state) {
  const utils::ReaderAliveGuard reader_alive(state->reader_thread_alive);
  livekit::DataTrackFrame frame;
  while (!state->stop.load() && state->stream && state->stream->read && state->stream->read(frame)) {
    if (!livekit_methods_.is_room_available()) {
      continue;
    }

    std::optional<rclcpp::SerializedMessage> serialized_msg;
    if (state->frame_encoding == livekit::DataTrackFrameEncoding::Json) {
      std::string error;
      serialized_msg = introspection::serializedMessageFromJson(
          state->ros_topic_type, std::string(frame.payload.begin(), frame.payload.end()), error);
      if (!serialized_msg) {
        diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000,
                             "Dropping invalid JSON frame from LiveKit data track '%s' from '%s': %s",
                             state->track_name.c_str(), state->publisher_identity.c_str(), error.c_str());
        continue;
      }
    } else {
      serialized_msg.emplace(frame.payload.size());
      auto& rcl_msg = serialized_msg->get_rcl_serialized_message();
      if (!frame.payload.empty()) {
        std::memcpy(rcl_msg.buffer, frame.payload.data(), frame.payload.size());
      } else {
        diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
        RCLCPP_WARN(logger_, "Received empty payload from LiveKit data track '%s' from '%s'", state->track_name.c_str(),
                    state->publisher_identity.c_str());
        return;
      }
      rcl_msg.buffer_length = frame.payload.size();
    }

    try {
      state->publisher->publish(*serialized_msg);
    } catch (const std::exception& e) {
      diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
      RCLCPP_WARN(logger_,
                  "Failed to publish inbound LiveKit data frame from '%s' "
                  "track '%s' to "
                  "ROS topic '%s': %s",
                  state->publisher_identity.c_str(), state->track_name.c_str(), state->ros_topic_name.c_str(),
                  e.what());
    }
  }

  if (state->stream && state->stream->terminal_error) {
    const auto terminal_error = state->stream->terminal_error();
    if (terminal_error) {
      diagnostic_state_.inbound_failures.fetch_add(1, std::memory_order_relaxed);
      RCLCPP_WARN(logger_, "LiveKit data track '%s' from '%s' ended with error: %s", state->track_name.c_str(),
                  state->publisher_identity.c_str(), terminal_error->c_str());
    }
  }
}

void TopicForwarder::setupLatencyMeasurement() {
  // Create the republisher before the first inbound probe can arrive.
  latency_rx_pub_ = rclcpp::create_publisher<ros_portal_msgs::msg::LatencyTimestamps>(
      node_interfaces_.node_parameters, node_interfaces_.node_topics, kLatencyTimestampRxTopic, rclcpp::QoS(10));

  // Outbound: subscribe to the probe topic and forward each message over a
  // dedicated LiveKit data track, stamping T1 (callback entry) and T2 (just
  // before the push) into the message content. Timestamps ride inside the ROS
  // message, so no data-track user_timestamp is used.
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = callback_group_;
  auto subscription = rclcpp::create_subscription<ros_portal_msgs::msg::LatencyTimestamps>(
      node_interfaces_.node_parameters, node_interfaces_.node_topics, kLatencyTimestampTopic, rclcpp::QoS(10),
      [this](ros_portal_msgs::msg::LatencyTimestamps::UniquePtr msg) {
        // T1: probe received by the sending bridge.
        const auto t1 = clock_->now();

        std::shared_ptr<DataTrackWriter> writer;
        {
          std::lock_guard<std::mutex> lock(latency_writer_mutex_);
          if (!latency_writer_) {
            const auto schema_result = schema_manager_.ensureSchemaDefined(kLatencyTimestampMsgType);
            if (!schema_result) {
              RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Latency: could not define schema for probe data track");
              return;
            }
            const auto result = livekit_methods_.publish_data_track(kLatencyTimestampTopic, schema_result.value());
            if (!result) {
              RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Latency: could not create probe data track: %s",
                                   result.error().c_str());
              return;
            }
            latency_writer_ = result.value();
          }
          writer = latency_writer_;
        }
        if (!writer || !writer->try_push) {
          return;
        }

        msg->t1 = t1;
        rclcpp::Serialization<ros_portal_msgs::msg::LatencyTimestamps> serializer;
        rclcpp::SerializedMessage serialized;
        // T2: about to hand the payload to LiveKit.
        msg->t2 = clock_->now();
        serializer.serialize_message(msg.get(), &serialized);
        const auto& rcl_msg = serialized.get_rcl_serialized_message();
        const auto push_result = writer->try_push(rcl_msg.buffer, rcl_msg.buffer_length);
        if (!push_result) {
          RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Latency: failed to push probe: %s",
                               push_result.error().c_str());
        }
      },
      sub_options);

  {
    std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
    subscriptions_[kLatencyTimestampTopic] = OutboundSubscription{std::move(subscription), std::nullopt};
  }

  RCLCPP_INFO(logger_, "Latency measurement enabled; forwarding '%s' and republishing inbound probes on '%s'",
              kLatencyTimestampTopic, kLatencyTimestampRxTopic);
}

void TopicForwarder::handleInboundLatencyTrack(const RemoteDataTrackDescriptor& descriptor) {
  if (!descriptor.subscribe) {
    RCLCPP_ERROR(logger_, "Latency: inbound probe track '%s' has no subscribe callback", descriptor.track_name.c_str());
    return;
  }

  std::shared_ptr<InboundDataTrackState> state;
  {
    std::lock_guard<std::mutex> lock(inbound_data_track_states_mutex_);
    if (inbound_data_track_states_.count(descriptor.sid) > 0) {
      return;
    }

    state = std::make_shared<InboundDataTrackState>();
    state->sid = descriptor.sid;
    state->track_name = descriptor.track_name;
    state->publisher_identity = descriptor.publisher_identity;
    state->ros_topic_name = kLatencyTimestampRxTopic;
    state->ros_topic_type = kLatencyTimestampMsgType;
    state->is_latency = true;

    const auto subscribe_result = descriptor.subscribe();
    if (!subscribe_result) {
      RCLCPP_ERROR(logger_, "Latency: failed to subscribe to probe track '%s': %s", descriptor.track_name.c_str(),
                   subscribe_result.error().c_str());
      return;
    }

    state->stream = subscribe_result.value();
    if (!state->stream || !state->stream->read || !state->stream->close) {
      RCLCPP_ERROR(logger_, "Latency: probe track '%s' returned an invalid stream", descriptor.track_name.c_str());
      return;
    }

    inbound_data_track_states_[descriptor.sid] = state;
    inbound_ros_topic_names_.insert(kLatencyTimestampRxTopic);
  }

  RCLCPP_INFO(logger_, "Latency: subscribed to probe track '%s' from '%s'; republishing on '%s'",
              descriptor.track_name.c_str(), descriptor.publisher_identity.c_str(), kLatencyTimestampRxTopic);

  try {
    state->thread = std::thread(&TopicForwarder::readInboundLatencyTrack, this, state);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger_, "Latency: failed to start probe reader thread for '%s': %s", descriptor.track_name.c_str(),
                 e.what());
    state->stop.store(true);
    if (state->stream && state->stream->close) {
      state->stream->close();
    }
    std::lock_guard<std::mutex> lock(inbound_data_track_states_mutex_);
    inbound_data_track_states_.erase(descriptor.sid);
    inbound_ros_topic_names_.erase(kLatencyTimestampRxTopic);
  }
}

void TopicForwarder::readInboundLatencyTrack(std::shared_ptr<InboundDataTrackState> state) {
  rclcpp::Serialization<ros_portal_msgs::msg::LatencyTimestamps> serializer;
  livekit::DataTrackFrame frame;
  while (!state->stop.load() && state->stream && state->stream->read && state->stream->read(frame)) {
    // T3: the receiving bridge got the probe off LiveKit.
    const auto t3 = clock_->now();
    if (frame.payload.empty()) {
      RCLCPP_WARN(logger_, "Latency: empty probe payload on '%s'", state->track_name.c_str());
      continue;
    }

    rclcpp::SerializedMessage serialized(frame.payload.size());
    auto& rcl_msg = serialized.get_rcl_serialized_message();
    std::memcpy(rcl_msg.buffer, frame.payload.data(), frame.payload.size());
    rcl_msg.buffer_length = frame.payload.size();

    ros_portal_msgs::msg::LatencyTimestamps msg;
    try {
      serializer.deserialize_message(&serialized, &msg);
    } catch (const std::exception& e) {
      RCLCPP_WARN(logger_, "Latency: failed to deserialize probe on '%s': %s", state->track_name.c_str(), e.what());
      continue;
    }

    msg.t3 = t3;
    if (latency_rx_pub_) {
      // T4: about to republish on ROS.
      msg.t4 = clock_->now();
      latency_rx_pub_->publish(msg);
    }
  }

  if (state->stream && state->stream->terminal_error) {
    const auto terminal_error = state->stream->terminal_error();
    if (terminal_error) {
      RCLCPP_WARN(logger_, "Latency: probe track '%s' from '%s' ended with error: %s", state->track_name.c_str(),
                  state->publisher_identity.c_str(), terminal_error->c_str());
    }
  }
}

void TopicForwarder::stopAllInboundDataTracks() {
  std::vector<std::string> inbound_sids;
  {
    const std::lock_guard<std::mutex> lock(inbound_data_track_states_mutex_);
    inbound_sids.reserve(inbound_data_track_states_.size());
    for (const auto& [sid, _] : inbound_data_track_states_) {
      inbound_sids.push_back(sid);
    }
  }

  for (const auto& sid : inbound_sids) {
    onDataTrackUnpublished(sid);
  }
}

void TopicForwarder::stopAllInboundVideoTracks() {
  std::vector<std::string> inbound_sids;
  {
    const std::lock_guard<std::mutex> lock(inbound_video_tracks_mutex_);
    inbound_sids.reserve(inbound_video_tracks_.size());
    for (const auto& [sid, _] : inbound_video_tracks_) {
      inbound_sids.push_back(sid);
    }
  }

  for (const auto& sid : inbound_sids) {
    onVideoTrackUnsubscribed(sid);
  }
}

void TopicForwarder::populateStatus(diagnostic_updater::DiagnosticStatusWrapper& status) {
  // Schema failures are reported through the outbound and inbound failure counters rather
  // than as their own fields. Each one is logged in detail by the schema manager.
  const auto schema_diagnostics = schema_manager_.diagnosticsSnapshot();
  const auto schema_outbound_failures = schema_diagnostics.define_failures + schema_diagnostics.render_failures +
                                        schema_diagnostics.encoding_mismatch_skips;
  const auto schema_inbound_rejections =
      schema_diagnostics.inbound_rejected_no_encoding + schema_diagnostics.inbound_rejected_name_mismatch +
      schema_diagnostics.inbound_rejected_remote_unavailable + schema_diagnostics.inbound_rejected_definition_differs;

  const auto outbound_failures =
      diagnostic_state_.outbound_failures.load(std::memory_order_relaxed) + schema_outbound_failures;
  const auto inbound_failures = diagnostic_state_.inbound_failures.load(std::memory_order_relaxed) +
                                diagnostic_state_.inbound_video.failures.load(std::memory_order_relaxed) +
                                schema_inbound_rejections;
  const auto inbound_video_stamp_fallbacks =
      diagnostic_state_.inbound_video.stamp_fallbacks.load(std::memory_order_relaxed);

  std::size_t outbound_data_tracks = 0U;
  std::size_t outbound_video_tracks = 0U;
  std::size_t outbound_subscriptions = 0U;
  std::size_t outbound_data_tracks_pending_writer = 0U;
  {
    const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
    outbound_data_tracks = data_topic_states_.size();
    outbound_video_tracks = image_topic_states_.size();
    outbound_subscriptions = subscriptions_.size();
    outbound_data_tracks_pending_writer =
        static_cast<std::size_t>(std::count_if(data_topic_states_.begin(), data_topic_states_.end(),
                                               [](const auto& entry) { return entry.second.writer == nullptr; }));
  }

  std::size_t inbound_data_tracks = 0U;
  std::size_t inbound_reader_threads_alive = 0U;
  {
    const std::lock_guard<std::mutex> lock(inbound_data_track_states_mutex_);
    inbound_data_tracks = inbound_data_track_states_.size();
    inbound_reader_threads_alive = static_cast<std::size_t>(std::count_if(
        inbound_data_track_states_.begin(), inbound_data_track_states_.end(),
        [](const auto& entry) { return entry.second->reader_thread_alive.load(std::memory_order_relaxed); }));
  }

  std::size_t inbound_video_tracks = 0U;
  std::size_t inbound_video_readers_alive = 0U;
  std::size_t inbound_video_tracks_paused = 0U;
  {
    const std::lock_guard<std::mutex> lock(inbound_video_tracks_mutex_);
    inbound_video_tracks = inbound_video_tracks_.size();
    for (const auto& [sid, track] : inbound_video_tracks_) {
      inbound_video_readers_alive += track->isReaderAlive() ? 1U : 0U;
      inbound_video_tracks_paused += track->isPaused() ? 1U : 0U;
    }
  }

  // Pending writers and stopped reader threads are not published as fields; they only
  // raise the summary to ERROR, which names the unavailable forwarding path.
  const bool audio_reader_unavailable = populateAudioStatus(status);
  const bool forwarding_unavailable = audio_reader_unavailable || outbound_data_tracks_pending_writer > 0U ||
                                      inbound_reader_threads_alive < inbound_data_tracks ||
                                      inbound_video_readers_alive < inbound_video_tracks;
  const bool failures_detected = outbound_failures > 0U || inbound_failures > 0U || audio_rejected_.load() > 0U ||
                                 audio_dropped_.load() > 0U || audio_publish_failures_.load() > 0U ||
                                 audio_capture_failures_.load() > 0U || audio_stream_failures_.load() > 0U;

  if (forwarding_unavailable) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "One or more forwarding paths are unavailable");
  } else if (failures_detected) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Topic forwarding failures or drops detected");
  } else {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Topic forwarding healthy");
  }

  status.add("outbound.data_tracks", outbound_data_tracks);
  status.add("outbound.video_tracks", outbound_video_tracks);
  status.add("outbound.subscriptions", outbound_subscriptions);
  status.add("outbound.failures", outbound_failures);
  status.add("inbound.data_tracks", inbound_data_tracks);
  status.add("inbound.video_tracks", inbound_video_tracks);
  status.add("inbound.video_tracks_paused", inbound_video_tracks_paused);
  status.add("inbound.video_stamp_fallbacks", inbound_video_stamp_fallbacks);
  status.add("inbound.failures", inbound_failures);
}

} // namespace ros_portal
