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

#include <algorithm>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/create_subscription.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/topic_statistics_state.hpp>
#include <stdexcept>
#include <utility>

#include "ros_portal/audio_tracks.hpp"
#include "ros_portal/utils/ros_utils.hpp"
#include "ros_portal/utils/topic_matcher.hpp"

namespace ros_portal {

namespace {
using SteadyClock = std::chrono::steady_clock;
constexpr std::size_t kRetiredAudioGidCapacity = 128U;
const char* rejectReason(std::string_view type) {
  if (type == kCompressedAudioMsgType) {
    return "CompressedAudio must be one opus packet of at most 100 ms per message";
  }
  if (isAudioCommonMessageType(type)) {
    return "AudioData needs a sibling audio_info AudioInfo with coding_format wave or mp3, a sample_format of "
           "S8, U8, S16LE, S16BE, S24LE, S32LE or F32LE, 8 to 48 kHz in 100 Hz steps, an unchanged rate, and at "
           "most 100 ms per message";
  }
  return "RawAudio must be pcm-s16 at 8 to 48 kHz in 100 Hz steps, at an unchanged rate, with at most 100 ms per "
         "message";
}

template <typename Message>
rclcpp::PublisherBase::SharedPtr createPublisher(const TopicForwarder::NodeInterfaces& node, const std::string& topic,
                                                 const rclcpp::QoS& qos,
                                                 std::shared_ptr<rclcpp::Publisher<Message>>& publisher) {
  auto parameters = node.node_parameters;
  auto topics = node.node_topics;
  publisher = rclcpp::create_publisher<Message>(parameters, topics, topic, qos);
  return publisher;
}
} // namespace

InboundAudioTrack::Publish makeInboundAudioPublish(const TopicForwarder::NodeInterfaces& node, const std::string& topic,
                                                   std::string_view type, const rclcpp::QoS& qos,
                                                   const rclcpp::Clock::SharedPtr& clock,
                                                   std::vector<rclcpp::PublisherBase::SharedPtr>& publishers) {
  if (type == kRawAudioMsgType) {
    std::shared_ptr<rclcpp::Publisher<foxglove_msgs::msg::RawAudio>> publisher;
    publishers.push_back(createPublisher(node, topic, qos, publisher));
    auto message = std::make_shared<foxglove_msgs::msg::RawAudio>();
    message->format = "pcm-s16";
    return [publisher, message, clock](const livekit::AudioFrame& frame) {
      message->timestamp = clock->now();
      message->sample_rate = static_cast<std::uint32_t>(frame.sampleRate());
      message->number_of_channels = static_cast<std::uint32_t>(frame.numChannels());
      writePcm16(frame.data(), message->data);
      publisher->publish(*message);
    };
  }

  // audio_common chunks carry no format, so publish it latched on the sibling AudioInfo topic.
  std::shared_ptr<rclcpp::Publisher<audio_common_msgs::msg::AudioInfo>> info_publisher;
  publishers.push_back(createPublisher(node, audioInfoTopic(topic),
                                       rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(), info_publisher));
  auto info = std::make_shared<audio_common_msgs::msg::AudioInfo>();
  info->sample_format = "S16LE";
  info->coding_format = "wave";
  const auto publish_info = [info_publisher, info](const livekit::AudioFrame& frame) {
    const auto rate = static_cast<std::uint32_t>(frame.sampleRate());
    const auto channels = static_cast<std::uint8_t>(frame.numChannels());
    if (info->sample_rate != rate || info->channels != channels) {
      info->sample_rate = rate;
      info->channels = channels;
      info->bitrate = rate * channels * 16U;
      info_publisher->publish(*info);
    }
  };
  if (type == kAudioDataStampedMsgType) {
    std::shared_ptr<rclcpp::Publisher<audio_common_msgs::msg::AudioDataStamped>> publisher;
    publishers.push_back(createPublisher(node, topic, qos, publisher));
    auto message = std::make_shared<audio_common_msgs::msg::AudioDataStamped>();
    return [publisher, message, clock, publish_info](const livekit::AudioFrame& frame) {
      publish_info(frame);
      message->header.stamp = clock->now();
      writePcm16(frame.data(), message->audio.data);
      publisher->publish(*message);
    };
  }
  std::shared_ptr<rclcpp::Publisher<audio_common_msgs::msg::AudioData>> publisher;
  publishers.push_back(createPublisher(node, topic, qos, publisher));
  auto message = std::make_shared<audio_common_msgs::msg::AudioData>();
  return [publisher, message, publish_info](const livekit::AudioFrame& frame) {
    publish_info(frame);
    writePcm16(frame.data(), message->data);
    publisher->publish(*message);
  };
}

void TopicForwarder::createAudioSubscriber(const std::string& topic_name, std::string_view topic_type) {
  const auto qos = determineQoS(topic_name);
  try {
    if (!livekit_methods_.publish_audio_track) {
      throw std::runtime_error("audio publish callback is unavailable");
    }
    auto track = std::make_shared<OutboundAudioTrack>(topic_name, livekit_methods_.publish_audio_track,
                                                      livekit_methods_.is_room_available, logger_,
                                                      audio_publish_failures_, audio_capture_failures_, topic_type);
    rclcpp::SubscriptionOptions options;
    options.callback_group = audio_callback_group_;
    if (!utils::isRosTopicStatisticsTopic(topic_name) &&
        utils::matchesAnyPattern(topic_name, options_.ros_topic_stats_topic_patterns)) {
      options.topic_stats_options.state = rclcpp::TopicStatisticsState::Enable;
      options.topic_stats_options.publish_topic = utils::rosTopicStatisticsTopic(topic_name);
    }
    const auto weak_track = std::weak_ptr<OutboundAudioTrack>(track);
    const auto forward = [this, topic_name, weak_track, reason = rejectReason(topic_type)](
                             const auto& message, const rclcpp::MessageInfo& info) {
      const auto current = weak_track.lock();
      if (!current || isInboundPublication(info)) {
        return;
      }
      switch (current->enqueue(message)) {
        case AudioPcmQueue::PushResult::Invalid:
          ++audio_rejected_;
          RCLCPP_ERROR_THROTTLE(logger_, *clock_, 5000, "Rejected audio on '%s': %s", topic_name.c_str(), reason);
          break;
        case AudioPcmQueue::PushResult::Overflow:
          ++audio_dropped_;
          break;
        case AudioPcmQueue::PushResult::Accepted:
          break;
      }
    };
    rclcpp::SubscriptionBase::SharedPtr subscription;
    rclcpp::SubscriptionBase::SharedPtr info_subscription;
    if (isAudioCommonMessageType(topic_type)) {
      const auto info_topic = audioInfoTopic(topic_name);
      rclcpp::SubscriptionOptions info_options;
      info_options.callback_group = audio_callback_group_;
      info_subscription = rclcpp::create_subscription<audio_common_msgs::msg::AudioInfo>(
          node_interfaces_.node_parameters, node_interfaces_.node_topics, info_topic, determineQoS(info_topic),
          [this, weak_track](const audio_common_msgs::msg::AudioInfo& info, const rclcpp::MessageInfo& message_info) {
            const auto current = weak_track.lock();
            if (current && !isInboundPublication(message_info)) {
              current->setInfo(info);
            }
          },
          info_options);
    }
    if (topic_type == kAudioDataMsgType) {
      subscription = rclcpp::create_subscription<audio_common_msgs::msg::AudioData>(
          node_interfaces_.node_parameters, node_interfaces_.node_topics, topic_name, qos,
          [forward](const audio_common_msgs::msg::AudioData& message, const rclcpp::MessageInfo& info) {
            forward(message, info);
          },
          options);
    } else if (topic_type == kAudioDataStampedMsgType) {
      subscription = rclcpp::create_subscription<audio_common_msgs::msg::AudioDataStamped>(
          node_interfaces_.node_parameters, node_interfaces_.node_topics, topic_name, qos,
          [forward](const audio_common_msgs::msg::AudioDataStamped& message, const rclcpp::MessageInfo& info) {
            forward(message, info);
          },
          options);
    } else if (topic_type == kCompressedAudioMsgType) {
      subscription = rclcpp::create_subscription<foxglove_msgs::msg::CompressedAudio>(
          node_interfaces_.node_parameters, node_interfaces_.node_topics, topic_name, qos,
          [forward](const foxglove_msgs::msg::CompressedAudio& message, const rclcpp::MessageInfo& info) {
            forward(message, info);
          },
          options);
    } else {
      subscription = rclcpp::create_subscription<foxglove_msgs::msg::RawAudio>(
          node_interfaces_.node_parameters, node_interfaces_.node_topics, topic_name, qos,
          [forward](const foxglove_msgs::msg::RawAudio& message, const rclcpp::MessageInfo& info) {
            forward(message, info);
          },
          options);
    }
    const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
    outbound_audio_tracks_.emplace(topic_name, std::move(track));
    subscriptions_.emplace(topic_name,
                           OutboundSubscription{std::move(subscription), std::nullopt, std::move(info_subscription)});
  } catch (const std::exception& error) {
    ++audio_publish_failures_;
    RCLCPP_ERROR(logger_, "Failed to subscribe to ROS audio '%s': %s", topic_name.c_str(), error.what());
  }
}

void TopicForwarder::refreshAudioPublishers() {
  if (!livekit_methods_.is_room_available()) {
    return;
  }
  std::vector<std::string> topics;
  {
    const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
    topics.assign(outbound_audio_topics_.begin(), outbound_audio_topics_.end());
  }
  const auto now = SteadyClock::now();
  for (const auto& topic : topics) {
    const auto endpoints = node_interfaces_.node_graph->get_publishers_info_by_topic(topic);
    const auto is_source = [&](const auto& endpoint) {
      return isAudioMessageType(endpoint.topic_type()) &&
             (endpoint.node_name() != node_interfaces_.node_base->get_name() ||
              endpoint.node_namespace() != node_interfaces_.node_base->get_namespace());
    };
    {
      const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
      const auto subscription = subscriptions_.find(topic);
      if (subscription != subscriptions_.end()) {
        const auto audio = outbound_audio_tracks_.find(topic);
        if (audio == outbound_audio_tracks_.end()) {
          continue; // A non-audio subscription took the topic after its audio route was reaped.
        }
        const auto& track = audio->second;
        auto& absent_since = subscription->second.publishers_absent_since;
        const bool has_source = std::any_of(endpoints.begin(), endpoints.end(), [&](const auto& endpoint) {
          return is_source(endpoint) && endpoint.topic_type() == track->rosType();
        });
        if (has_source) {
          absent_since.reset();
        } else if (!absent_since) {
          absent_since = now;
          track->discard();
        }
        continue;
      }
    }
    const auto source = std::find_if(endpoints.begin(), endpoints.end(), is_source);
    if (source != endpoints.end()) {
      createAudioSubscriber(topic, source->topic_type());
    }
  }
}

void TopicForwarder::onAudioTrackUnsubscribed(const std::string& sid) {
  std::shared_ptr<InboundAudioTrack> track;
  {
    const std::lock_guard<std::mutex> lock(inbound_audio_mutex_);
    const auto entry = inbound_audio_tracks_.find(sid);
    if (entry == inbound_audio_tracks_.end()) {
      return;
    }
    track = std::move(entry->second);
    inbound_audio_tracks_.erase(entry);
    const auto& gids = track->gids();
    retired_audio_gids_.insert(retired_audio_gids_.end(), gids.begin(), gids.end());
    if (retired_audio_gids_.size() > kRetiredAudioGidCapacity) {
      retired_audio_gids_.erase(retired_audio_gids_.begin(), retired_audio_gids_.end() - kRetiredAudioGidCapacity);
    }
  }
  track->stop();
}

bool TopicForwarder::isReservedAudioTopic(const std::string& topic) {
  const std::lock_guard<std::mutex> lock(inbound_audio_mutex_);
  return std::any_of(inbound_audio_tracks_.begin(), inbound_audio_tracks_.end(),
                     [&topic](const auto& entry) { return entry.second->topic() == topic; });
}

bool TopicForwarder::isInboundAudioPublication(const rmw_gid_t& gid) {
  const auto matches = [&gid](const AudioWriterGid& writer) {
    return std::equal(writer.begin(), writer.end(), gid.data);
  };
  const std::lock_guard<std::mutex> lock(inbound_audio_mutex_);
  if (std::any_of(retired_audio_gids_.begin(), retired_audio_gids_.end(), matches)) {
    return true;
  }
  return std::any_of(inbound_audio_tracks_.begin(), inbound_audio_tracks_.end(), [&matches](const auto& entry) {
    const auto& gids = entry.second->gids();
    return std::any_of(gids.begin(), gids.end(), matches);
  });
}

void TopicForwarder::updateInboundAudioDemand() {
  std::vector<std::shared_ptr<InboundAudioTrack>> tracks;
  {
    const std::lock_guard<std::mutex> lock(inbound_audio_mutex_);
    tracks.reserve(inbound_audio_tracks_.size());
    for (const auto& [sid, track] : inbound_audio_tracks_) {
      tracks.push_back(track);
    }
  }
  for (const auto& track : tracks) {
    track->updateDemand();
  }
}

void TopicForwarder::discardOutboundAudio() {
  const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
  for (const auto& [topic, track] : outbound_audio_tracks_) {
    track->discard();
  }
}

void TopicForwarder::stopAudioTracks() {
  decltype(outbound_audio_tracks_) outbound;
  decltype(inbound_audio_tracks_) inbound;
  {
    const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
    outbound.swap(outbound_audio_tracks_);
  }
  for (const auto& [topic, track] : outbound) {
    track->stop();
  }
  {
    const std::lock_guard<std::mutex> lock(inbound_audio_mutex_);
    inbound.swap(inbound_audio_tracks_);
  }
  for (const auto& [sid, track] : inbound) {
    track->stop();
  }
}

bool TopicForwarder::populateAudioStatus(diagnostic_updater::DiagnosticStatusWrapper& status) {
  std::size_t outbound = 0;
  {
    const std::lock_guard<std::mutex> lock(outbound_topics_mutex_);
    for (const auto& [topic, track] : outbound_audio_tracks_) {
      outbound += track->published() ? 1U : 0U;
    }
  }
  std::size_t inbound = 0;
  std::size_t paused = 0;
  std::size_t alive = 0;
  {
    const std::lock_guard<std::mutex> lock(inbound_audio_mutex_);
    inbound = inbound_audio_tracks_.size();
    for (const auto& [sid, track] : inbound_audio_tracks_) {
      paused += track->paused() ? 1U : 0U;
      alive += track->alive() ? 1U : 0U;
    }
  }
  status.add("outbound.audio_tracks", outbound);
  status.add("outbound.audio_rejected_frame_chunks", audio_rejected_.load());
  status.add("outbound.audio_queue_drops", audio_dropped_.load());
  status.add("outbound.audio_publish_failures", audio_publish_failures_.load());
  status.add("outbound.audio_capture_failures", audio_capture_failures_.load());
  status.add("inbound.audio_tracks", inbound);
  status.add("inbound.audio_tracks_paused", paused);
  status.add("inbound.audio_readers_alive", alive);
  status.add("inbound.audio_stream_failures", audio_stream_failures_.load());
  return alive < inbound;
}

} // namespace ros_portal
