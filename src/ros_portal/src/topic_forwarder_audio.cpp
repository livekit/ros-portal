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

#include <livekit/remote_track_publication.h>
#include <livekit/track.h>

// Compile the vendored decoder once, in this translation unit.
#define MINIMP3_IMPLEMENTATION
#include <minimp3.h>

#include <rclcpp/create_publisher.hpp>
#include <rclcpp/create_subscription.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/topic_statistics_state.hpp>
#include <stdexcept>
#include <utility>

#include "audio_tracks.hpp"
#include "ros_portal/utils/reader_alive_guard.hpp"
#include "ros_portal/utils/ros_utils.hpp"
#include "ros_portal/utils/topic_matcher.hpp"

namespace ros_portal {

namespace {
using SteadyClock = std::chrono::steady_clock;
constexpr std::size_t kRetiredAudioGidCapacity = 128U;
constexpr auto kAudioPublishRetry = std::chrono::seconds(1);
constexpr int kOpusRate = 48000;
constexpr std::size_t kMaxOpusInputBytes = 16'384U;
constexpr std::size_t kMaxMp3InputBytes = 16'384U;
// Enough input for the decoder to find a frame when no valid header starts the buffer.
constexpr int kMp3ResyncBytes = 2 * MAX_FREE_FORMAT_FRAME_SIZE + HDR_SIZE;

/// @brief Compare ASCII text with a lowercase literal.
bool equalsIgnoreCase(std::string_view left, std::string_view lowercase) {
  return std::equal(left.begin(), left.end(), lowercase.begin(), lowercase.end(),
                    [](char a, char b) { return std::tolower(static_cast<unsigned char>(a)) == b; });
}

const char* rejectReason(std::string_view type) {
  if (type == kCompressedAudioMsgType) {
    return "CompressedAudio must be one opus packet per message";
  }
  if (isAudioCommonMessageType(type)) {
    return "AudioData needs a sibling audio_info AudioInfo with coding_format wave or mp3, a sample_format of "
           "S8, U8, S16LE, S16BE, S24LE, S32LE or F32LE, and 8 to 48 kHz in 100 Hz steps";
  }
  return "RawAudio must be pcm-s16 at 8 to 48 kHz in 100 Hz steps";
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

InboundAudioTrack::Publish makeInboundAudioPublish(const TopicForwarder::NodeInterfaces& node,
                                                   const std::string& topic, std::string_view type,
                                                   const rclcpp::QoS& qos, const rclcpp::Clock::SharedPtr& clock,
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

OutboundAudioTrack::OutboundAudioTrack(std::string topic, TopicForwarder::PublishAudioTrack publish,
                                       IsRoomAvailableFn available, rclcpp::Logger logger,
                                       std::atomic<std::uint64_t>& publish_failures,
                                       std::atomic<std::uint64_t>& capture_failures, std::string_view ros_type)
    : topic_(std::move(topic)),
      ros_type_(ros_type),
      publish_(std::move(publish)),
      available_(std::move(available)),
      logger_(std::move(logger)),
      publish_failures_(publish_failures),
      capture_failures_(capture_failures),
      thread_(&OutboundAudioTrack::run, this) {}

OutboundAudioTrack::~OutboundAudioTrack() { stop(); }

AudioPcmQueue::PushResult OutboundAudioTrack::enqueue(const foxglove_msgs::msg::RawAudio& message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_ || !available_()) {
    return AudioPcmQueue::PushResult::Accepted;
  }
  if (message.format != "pcm-s16" || message.sample_rate > static_cast<std::uint32_t>(kMaxAudioRate) ||
      message.number_of_channels > static_cast<std::uint32_t>(kMaxAudioChannels) ||
      !readPcmMono("S16LE", static_cast<int>(message.number_of_channels), message.data, pcm_)) {
    resetInput();
    return AudioPcmQueue::PushResult::Invalid;
  }
  return enqueuePcm(static_cast<int>(message.sample_rate));
}

AudioPcmQueue::PushResult OutboundAudioTrack::enqueue(const audio_common_msgs::msg::AudioData& message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_ || !available_()) {
    return AudioPcmQueue::PushResult::Accepted;
  }
  if (info_ && equalsIgnoreCase(info_->coding_format, "mp3")) {
    return enqueueMp3(message.data);
  }
  if (!info_ || !equalsIgnoreCase(info_->coding_format, "wave") ||
      info_->sample_rate > static_cast<std::uint32_t>(kMaxAudioRate) ||
      !readPcmMono(info_->sample_format, info_->channels, message.data, pcm_)) {
    resetInput();
    return AudioPcmQueue::PushResult::Invalid;
  }
  return enqueuePcm(static_cast<int>(info_->sample_rate));
}

AudioPcmQueue::PushResult OutboundAudioTrack::enqueue(const audio_common_msgs::msg::AudioDataStamped& message) {
  return enqueue(message.audio);
}

void OutboundAudioTrack::setInfo(const audio_common_msgs::msg::AudioInfo& info) {
  const std::lock_guard<std::mutex> lock(mutex_);
  // audio_capture republishes the same info every 5 s; only a real change resets the decoder.
  if (info_ != info) {
    info_ = info;
    resetInput();
  }
}

AudioPcmQueue::PushResult OutboundAudioTrack::enqueueMp3(const std::vector<std::uint8_t>& data) {
  if (data.empty() || data.size() > kMaxMp3InputBytes) {
    resetInput();
    return AudioPcmQueue::PushResult::Invalid;
  }
  mp3_input_.insert(mp3_input_.end(), data.begin(), data.end());
  mp3_pcm_.resize(MINIMP3_MAX_SAMPLES_PER_FRAME);
  auto result = AudioPcmQueue::PushResult::Accepted;
  std::size_t offset = 0;
  while (offset < mp3_input_.size()) {
    const auto* input = mp3_input_.data() + offset;
    const auto remaining = static_cast<int>(mp3_input_.size() - offset);
    // ROS chunks split MP3 frames. The decoder drops its sync on a cut frame, so wait for the whole
    // frame and the next header. Without a valid header, wait for enough input to resync.
    int needed = kMp3ResyncBytes;
    if (remaining >= HDR_SIZE && hdr_valid(input) != 0) {
      const int frame_bytes = hdr_frame_bytes(input, mp3_.free_format_bytes);
      needed = frame_bytes > 0 ? frame_bytes + hdr_padding(input) + HDR_SIZE : kMp3ResyncBytes;
    }
    if (remaining < needed) {
      break;
    }
    mp3dec_frame_info_t frame{};
    const int samples = mp3dec_decode_frame(&mp3_, input, remaining, mp3_pcm_.data(), &frame);
    if (frame.frame_bytes <= 0) {
      break;
    }
    offset += static_cast<std::size_t>(frame.frame_bytes);
    // Zero samples means skipped tag data or a frame without its bit reservoir.
    if (samples <= 0 || frame.channels <= 0) {
      continue;
    }
    mixToMono(mp3_pcm_.data(), static_cast<std::size_t>(samples), frame.channels, pcm_);
    const auto pushed = enqueuePcm(frame.hz);
    if (pushed == AudioPcmQueue::PushResult::Invalid) {
      return pushed;
    }
    if (pushed == AudioPcmQueue::PushResult::Overflow) {
      result = pushed;
    }
  }
  mp3_input_.erase(mp3_input_.begin(), mp3_input_.begin() + static_cast<std::ptrdiff_t>(offset));
  return result;
}

AudioPcmQueue::PushResult OutboundAudioTrack::enqueue(const foxglove_msgs::msg::CompressedAudio& message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_ || !available_()) {
    return AudioPcmQueue::PushResult::Accepted;
  }
  if (SteadyClock::now() - last_chunk_ > kAudioQueueDuration) {
    resetInput();
  }
  if (message.format != "opus" || message.data.empty() || message.data.size() > kMaxOpusInputBytes) {
    resetInput();
    return AudioPcmQueue::PushResult::Invalid;
  }
  const auto bytes = static_cast<opus_int32>(message.data.size());
  const int samples = opus_packet_get_nb_samples(message.data.data(), bytes, kOpusRate);
  if (samples <= 0 || samples > kOpusRate / 10) {
    resetInput();
    return AudioPcmQueue::PushResult::Invalid;
  }
  if (!decoder_) {
    decoder_.reset(opus_decoder_create(kOpusRate, kOutboundAudioChannels, nullptr));
  }
  pcm_.resize(static_cast<std::size_t>(samples));
  if (!decoder_ || opus_decode(decoder_.get(), message.data.data(), bytes, pcm_.data(), samples, 0) != samples) {
    resetInput();
    return AudioPcmQueue::PushResult::Invalid;
  }
  return enqueuePcm(kOpusRate);
}

AudioPcmQueue::PushResult OutboundAudioTrack::enqueuePcm(int rate) {
  const auto now = SteadyClock::now();
  if (now - last_chunk_ > kAudioQueueDuration) {
    queue_.clear();
  }
  // The LiveKit AudioSource keeps its first rate, so a new rate cannot be forwarded.
  if (queue_.rate() != 0 && rate != queue_.rate() && rate != logged_rate_change_) {
    logged_rate_change_ = rate;
    RCLCPP_ERROR(logger_, "Audio on '%s' changed sample rate from %d Hz to %d Hz; restart the node to forward it",
                 topic_.c_str(), queue_.rate(), rate);
  }
  const auto result = queue_.push(rate, kOutboundAudioChannels, pcm_);
  if (result == AudioPcmQueue::PushResult::Invalid) {
    resetInput();
    return result;
  }
  last_chunk_ = now;
  changed_.notify_one();
  return result;
}

void OutboundAudioTrack::resetInput() {
  queue_.clear();
  if (decoder_) {
    (void)opus_decoder_ctl(decoder_.get(), OPUS_RESET_STATE);
  }
  mp3dec_init(&mp3_);
  mp3_input_.clear();
}

void OutboundAudioTrack::discard() {
  const std::lock_guard<std::mutex> lock(mutex_);
  resetInput();
}

void OutboundAudioTrack::stop() {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    stopped_ = true;
    queue_.clear();
  }
  changed_.notify_one();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void OutboundAudioTrack::run() {
  TopicForwarder::AudioTrackSink sink;
  livekit::AudioFrame frame;
  auto next_capture = SteadyClock::now();
  auto next_publish = next_capture;
  auto next_capture_warning = next_capture;

  while (true) {
    int rate = 0;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      changed_.wait(lock, [this]() { return stopped_ || queue_.ready(); });
      changed_.wait_until(lock, next_capture, [this]() { return stopped_; });
      if (stopped_) {
        break;
      }
      if (!available_() || SteadyClock::now() - last_chunk_ > kAudioQueueDuration) {
        queue_.clear();
      }
      if (!queue_.ready()) {
        continue;
      }
      rate = queue_.rate();
      if (frame.sampleRate() != rate) {
        frame = livekit::AudioFrame::create(rate, kOutboundAudioChannels, rate / 100);
      }
      queue_.pop(frame.data());
    }
    const auto popped = SteadyClock::now();

    if (!sink.capture_frame && SteadyClock::now() >= next_publish) {
      next_publish = SteadyClock::now() + kAudioPublishRetry;
      try {
        sink = publish_(topic_, rate, kOutboundAudioChannels);
      } catch (const std::exception& error) {
        RCLCPP_WARN(logger_, "Failed to publish LiveKit audio track '%s': %s", topic_.c_str(), error.what());
      }
      published_.store(static_cast<bool>(sink.capture_frame));
      if (sink.capture_frame) {
        RCLCPP_INFO(logger_, "Published ROS audio '%s' as a LiveKit track (%d Hz mono)", topic_.c_str(), rate);
      } else if (available_()) {
        // An unavailable room returns an empty sink without failing.
        ++publish_failures_;
      }
    }
    const auto now = SteadyClock::now();
    next_capture = (now >= next_capture + kAudioFramePeriod ? now : next_capture) + kAudioFramePeriod;
    // Drop a frame that went stale while publish_ blocked.
    if (sink.capture_frame && available_() && now - popped < kAudioQueueDuration) {
      try {
        sink.capture_frame(frame);
      } catch (const std::exception& error) {
        ++capture_failures_;
        if (SteadyClock::now() >= next_capture_warning) {
          next_capture_warning = SteadyClock::now() + std::chrono::seconds(5);
          RCLCPP_WARN(logger_, "Failed to capture LiveKit audio for '%s': %s", topic_.c_str(), error.what());
        }
      }
    }
  }

  if (sink.unpublish) {
    try {
      sink.unpublish();
    } catch (const std::exception& error) {
      ++publish_failures_;
      RCLCPP_WARN(logger_, "Failed to unpublish LiveKit audio track '%s': %s", topic_.c_str(), error.what());
    }
  }
}

InboundAudioTrack::InboundAudioTrack(Route route, Publish publish, std::vector<AudioWriterGid> writer_gids,
                                     std::shared_ptr<livekit::AudioStream> stream,
                                     std::shared_ptr<livekit::RemoteTrackPublication> publication,
                                     IsRoomAvailableFn available, std::function<bool()> has_consumer,
                                     rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger,
                                     std::atomic<std::uint64_t>& failures)
    : route_(std::move(route)),
      publish_(std::move(publish)),
      writer_gids_(std::move(writer_gids)),
      stream_(std::move(stream)),
      publication_(std::move(publication)),
      available_(std::move(available)),
      has_consumer_(std::move(has_consumer)),
      clock_(std::move(clock)),
      logger_(std::move(logger)),
      failures_(failures) {}

InboundAudioTrack::~InboundAudioTrack() { stop(); }

void InboundAudioTrack::start() {
  alive_.store(true);
  try {
    thread_ = std::thread(&InboundAudioTrack::run, this);
  } catch (...) {
    alive_.store(false);
    throw;
  }
}

void InboundAudioTrack::stop() {
  bool was_stopped = false;
  {
    // Wait for an in-flight updateDemand so setEnabled never runs after stop.
    const std::lock_guard<std::mutex> lock(demand_mutex_);
    was_stopped = stopped_.exchange(true);
  }
  if (!was_stopped) {
    stream_->close();
  }
  if (thread_.joinable()) {
    thread_.join();
  }
}

void InboundAudioTrack::updateDemand() {
  const std::lock_guard<std::mutex> lock(demand_mutex_);
  if (stopped_.load() || !available_()) {
    wanted_.store(false);
    return;
  }
  try {
    const bool wanted = has_consumer_();
    wanted_.store(wanted);
    if (publication_ && wanted == paused_.load() &&
        (publication_->setEnabled(wanted) || publication_->enabled() == wanted)) {
      paused_.store(!wanted);
    }
  } catch (const std::exception& error) {
    ++failures_;
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Failed to change demand for LiveKit audio '%s' from '%s': %s",
                         route_.name.c_str(), route_.identity.c_str(), error.what());
  }
}

void InboundAudioTrack::run() {
  const utils::ReaderAliveGuard alive(alive_);
  try {
    livekit::AudioFrameEvent event;
    while (!stopped_.load() && stream_->read(event)) {
      if (stopped_.load() || !available_() || paused_.load() || !wanted_.load()) {
        continue;
      }
      const auto& frame = event.frame;
      if (frame.sampleRate() <= 0 || frame.numChannels() <= 0 || frame.data().empty() ||
          frame.data().size() % static_cast<std::size_t>(frame.numChannels()) != 0U) {
        ++failures_;
        continue;
      }
      publish_(frame);
    }
  } catch (const std::exception& error) {
    ++failures_;
    RCLCPP_WARN(logger_, "LiveKit audio reader '%s' from '%s' failed: %s", route_.name.c_str(), route_.identity.c_str(),
                error.what());
  }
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
    options.callback_group = callback_group_;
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
      info_options.callback_group = callback_group_;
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
        const auto& track = outbound_audio_tracks_.at(topic);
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
  status.add("outbound.audio_rejected_frames", audio_rejected_.load());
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
