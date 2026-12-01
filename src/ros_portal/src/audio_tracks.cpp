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

#include "ros_portal/audio_tracks.hpp"

#include <livekit/audio_stream.h>
#include <livekit/remote_track_publication.h>
#include <opus/opus.h>

// Compile the vendored decoder once, in this translation unit.
#define MINIMP3_IMPLEMENTATION
#include <minimp3.h>

#include <algorithm>
#include <cctype>
#include <exception>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/logging.hpp>
#include <stdexcept>
#include <utility>

#include "ros_portal/utils/reader_alive_guard.hpp"

namespace ros_portal {

namespace {
using SteadyClock = std::chrono::steady_clock;
using WriteRegion = utils::AudioPcmQueue::WriteRegion;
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

struct OutboundAudioTrack::Mp3Decoder {
  mp3dec_t state{};
};

OutboundAudioTrack::OutboundAudioTrack(std::string topic, TopicForwarder::PublishAudioTrack publish,
                                       IsRoomAvailableFn available, rclcpp::Logger logger,
                                       std::function<void(Failure)> on_failure, std::string_view ros_type,
                                       InputClock input_clock, bool gate_open)
    : topic_(std::move(topic)),
      ros_type_(ros_type),
      publish_(std::move(publish)),
      available_(std::move(available)),
      logger_(std::move(logger)),
      on_failure_(std::move(on_failure)),
      input_clock_(std::move(input_clock)),
      decoder_(nullptr, opus_decoder_destroy),
      mp3_(std::make_unique<Mp3Decoder>()),
      gate_open_(gate_open),
      thread_(&OutboundAudioTrack::run, this) {}

OutboundAudioTrack::~OutboundAudioTrack() { stop(); }

utils::AudioPcmQueue::PushResult OutboundAudioTrack::enqueue(const foxglove_msgs::msg::RawAudio& message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_ || !gate_open_ || !available_()) {
    return utils::AudioPcmQueue::PushResult::Accepted;
  }
  if (message.format != "pcm-s16" || message.sample_rate > static_cast<std::uint32_t>(utils::kMaxAudioRate) ||
      message.number_of_channels > static_cast<std::uint32_t>(utils::kMaxAudioChannels)) {
    resetInput();
    return utils::AudioPcmQueue::PushResult::Invalid;
  }
  const auto channels = static_cast<int>(message.number_of_channels);
  const auto count = utils::pcmS16LeSampleCount(channels, message.data.size());
  if (count == 0) {
    resetInput();
    return utils::AudioPcmQueue::PushResult::Invalid;
  }
  const auto rate = static_cast<int>(message.sample_rate);
  prepareInput(rate);
  const auto* data = message.data.data();
  const auto result = queue_.pushDecoded(rate, count, [data, channels](WriteRegion first, WriteRegion second) {
    utils::decodePcmS16Le(data, channels, first.data, first.size);
    if (second.size != 0) {
      const auto offset = first.size * static_cast<std::size_t>(channels) * 2U;
      utils::decodePcmS16Le(data + offset, channels, second.data, second.size);
    }
    return true;
  });
  return finishEnqueue(result);
}

utils::AudioPcmQueue::PushResult OutboundAudioTrack::enqueue(const audio_common_msgs::msg::AudioData& message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_ || !gate_open_ || !available_()) {
    return utils::AudioPcmQueue::PushResult::Accepted;
  }
  if (info_ && equalsIgnoreCase(info_->coding_format, "mp3")) {
    return enqueueMp3(message.data);
  }
  if (!info_ || !equalsIgnoreCase(info_->coding_format, "wave") ||
      info_->sample_rate > static_cast<std::uint32_t>(utils::kMaxAudioRate) ||
      !utils::readPcmMono(info_->sample_format, info_->channels, message.data, pcm_)) {
    resetInput();
    return utils::AudioPcmQueue::PushResult::Invalid;
  }
  return enqueuePcm(static_cast<int>(info_->sample_rate));
}

utils::AudioPcmQueue::PushResult OutboundAudioTrack::enqueue(const audio_common_msgs::msg::AudioDataStamped& message) {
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

utils::AudioPcmQueue::PushResult OutboundAudioTrack::enqueueMp3(const std::vector<std::uint8_t>& data) {
  if (data.empty() || data.size() > kMaxMp3InputBytes) {
    resetInput();
    return utils::AudioPcmQueue::PushResult::Invalid;
  }
  mp3_input_.insert(mp3_input_.end(), data.begin(), data.end());
  mp3_pcm_.resize(MINIMP3_MAX_SAMPLES_PER_FRAME);
  auto result = utils::AudioPcmQueue::PushResult::Accepted;
  std::size_t offset = 0;
  while (offset < mp3_input_.size()) {
    const auto* input = mp3_input_.data() + offset;
    const auto remaining = static_cast<int>(mp3_input_.size() - offset);
    // ROS chunks split MP3 frames. The decoder drops its sync on a cut frame, so wait for the whole
    // frame and the next header. Without a valid header, wait for enough input to resync.
    int needed = kMp3ResyncBytes;
    if (remaining >= HDR_SIZE && hdr_valid(input) != 0) {
      const int frame_bytes = hdr_frame_bytes(input, mp3_->state.free_format_bytes);
      needed = frame_bytes > 0 ? frame_bytes + hdr_padding(input) + HDR_SIZE : kMp3ResyncBytes;
    }
    if (remaining < needed) {
      break;
    }
    mp3dec_frame_info_t frame{};
    const int samples = mp3dec_decode_frame(&mp3_->state, input, remaining, mp3_pcm_.data(), &frame);
    if (frame.frame_bytes <= 0) {
      break;
    }
    offset += static_cast<std::size_t>(frame.frame_bytes);
    // Zero samples means skipped tag data or a frame without its bit reservoir.
    if (samples <= 0 || frame.channels <= 0) {
      continue;
    }
    utils::mixToMono(mp3_pcm_.data(), static_cast<std::size_t>(samples), frame.channels, pcm_);
    const auto pushed = enqueuePcm(frame.hz);
    if (pushed == utils::AudioPcmQueue::PushResult::Invalid) {
      return pushed;
    }
    if (pushed == utils::AudioPcmQueue::PushResult::Overflow) {
      result = pushed;
    }
  }
  mp3_input_.erase(mp3_input_.begin(), mp3_input_.begin() + static_cast<std::ptrdiff_t>(offset));
  return result;
}

utils::AudioPcmQueue::PushResult OutboundAudioTrack::enqueue(const foxglove_msgs::msg::CompressedAudio& message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_ || !gate_open_ || !available_()) {
    return utils::AudioPcmQueue::PushResult::Accepted;
  }
  if (input_clock_() - last_chunk_ > utils::kAudioInputTimeout) {
    resetInput();
  }
  if (message.format != "opus" || message.data.empty() || message.data.size() > kMaxOpusInputBytes) {
    resetInput();
    return utils::AudioPcmQueue::PushResult::Invalid;
  }
  const auto bytes = static_cast<opus_int32>(message.data.size());
  const int samples = opus_packet_get_nb_samples(message.data.data(), bytes, kOpusRate);
  if (samples <= 0 || samples > kOpusRate * utils::kMaxAudioChunkDuration.count() / 1000) {
    resetInput();
    return utils::AudioPcmQueue::PushResult::Invalid;
  }
  if (!decoder_) {
    decoder_.reset(opus_decoder_create(kOpusRate, utils::kOutboundAudioChannels, nullptr));
  }
  if (!decoder_) {
    resetInput();
    return utils::AudioPcmQueue::PushResult::Invalid;
  }
  prepareInput(kOpusRate);
  const auto count = static_cast<std::size_t>(samples);
  const auto* data = message.data.data();
  const auto result =
      queue_.pushDecoded(kOpusRate, count, [this, data, bytes, samples, count](WriteRegion first, WriteRegion second) {
        auto* output = first.data;
        if (second.size != 0) {
          // Opus requires a contiguous output buffer, even when the queue wraps.
          opus_scratch_.resize(count);
          output = opus_scratch_.data();
        }
        if (opus_decode(decoder_.get(), data, bytes, output, samples, 0) != samples) {
          return false;
        }
        if (second.size != 0) {
          std::copy_n(output, first.size, first.data);
          std::copy_n(output + first.size, second.size, second.data);
        }
        return true;
      });
  return finishEnqueue(result);
}

utils::AudioPcmQueue::PushResult OutboundAudioTrack::enqueuePcm(int rate) {
  prepareInput(rate);
  return finishEnqueue(queue_.push(rate, utils::kOutboundAudioChannels, pcm_));
}

void OutboundAudioTrack::prepareInput(int rate) {
  if (publishing_ || input_clock_() - last_chunk_ > utils::kAudioInputTimeout) {
    queue_.clear();
  }
  // The LiveKit AudioSource keeps its first rate, so a new rate cannot be forwarded.
  if (queue_.rate() != 0 && rate != queue_.rate() && rate != logged_rate_change_) {
    logged_rate_change_ = rate;
    RCLCPP_ERROR(logger_, "Audio on '%s' changed sample rate from %d Hz to %d Hz; restart the node to forward it",
                 topic_.c_str(), queue_.rate(), rate);
  }
}

utils::AudioPcmQueue::PushResult OutboundAudioTrack::finishEnqueue(utils::AudioPcmQueue::PushResult result) {
  if (result == utils::AudioPcmQueue::PushResult::Invalid) {
    resetInput();
    return result;
  }
  last_chunk_ = input_clock_();
  changed_.notify_one();
  return result;
}

void OutboundAudioTrack::resetInput() {
  queue_.clear();
  if (decoder_) {
    (void)opus_decoder_ctl(decoder_.get(), OPUS_RESET_STATE);
  }
  mp3dec_init(&mp3_->state);
  mp3_input_.clear();
}

void OutboundAudioTrack::discard() {
  const std::lock_guard<std::mutex> lock(mutex_);
  resetInput();
}

void OutboundAudioTrack::setGateOpen(bool open) {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (gate_open_ == open) {
      return;
    }
    gate_open_ = open;
    gate_changed_ = true;
    resetInput();
  }
  changed_.notify_one();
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
    bool publish_now = false;
    bool gate_changed = false;
    bool muted = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      changed_.wait(lock, [this]() { return stopped_ || gate_changed_ || queue_.ready(); });
      changed_.wait_until(lock, next_capture, [this]() { return stopped_; });
      if (stopped_) {
        break;
      }
      gate_changed = std::exchange(gate_changed_, false);
      muted = !gate_open_;
      if (!available_() || input_clock_() - last_chunk_ > utils::kAudioInputTimeout) {
        queue_.clear();
      }
      if (queue_.ready()) {
        rate = queue_.rate();
        if (frame.sampleRate() != rate) {
          frame = livekit::AudioFrame::create(rate, utils::kOutboundAudioChannels, rate / 100);
        }
        queue_.pop(frame.data());
      }
      publish_now = rate != 0 && !sink.capture_frame && SteadyClock::now() >= next_publish;
      publishing_ = publish_now;
    }
    // A track is published only after the gate opens, so it starts unmuted.
    if (gate_changed && sink.set_muted) {
      try {
        sink.set_muted(muted);
        RCLCPP_INFO(logger_, "%s LiveKit audio track '%s'", muted ? "Muted" : "Unmuted", topic_.c_str());
      } catch (const std::exception& error) {
        on_failure_(Failure::Publish);
        RCLCPP_WARN(logger_, "Failed to change mute state of LiveKit audio track '%s': %s", topic_.c_str(),
                    error.what());
      }
    }
    if (rate == 0) {
      continue;
    }
    const auto popped = SteadyClock::now();

    if (publish_now) {
      next_publish = SteadyClock::now() + kAudioPublishRetry;
      try {
        sink = publish_(topic_, rate, utils::kOutboundAudioChannels);
      } catch (const std::exception& error) {
        RCLCPP_WARN(logger_, "Failed to publish LiveKit audio track '%s': %s", topic_.c_str(), error.what());
      }
      {
        const std::lock_guard<std::mutex> lock(mutex_);
        publishing_ = false;
      }
      published_.store(static_cast<bool>(sink.capture_frame));
      if (sink.capture_frame) {
        RCLCPP_INFO(logger_, "Published ROS audio '%s' as a LiveKit track (%d Hz mono)", topic_.c_str(), rate);
      } else if (available_()) {
        // An unavailable room returns an empty sink without failing.
        on_failure_(Failure::Publish);
      }
    }
    const auto now = SteadyClock::now();
    next_capture = (now >= next_capture + utils::kAudioFramePeriod ? now : next_capture) + utils::kAudioFramePeriod;
    // Drop a frame that went stale while publish_ blocked.
    if (sink.capture_frame && available_() && now - popped < utils::kAudioQueueDuration) {
      try {
        sink.capture_frame(frame);
      } catch (const std::exception& error) {
        on_failure_(Failure::Capture);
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
      on_failure_(Failure::Publish);
      RCLCPP_WARN(logger_, "Failed to unpublish LiveKit audio track '%s': %s", topic_.c_str(), error.what());
    }
  }
}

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
      utils::writePcm16(frame.data(), message->data);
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
      utils::writePcm16(frame.data(), message->audio.data);
      publisher->publish(*message);
    };
  }
  std::shared_ptr<rclcpp::Publisher<audio_common_msgs::msg::AudioData>> publisher;
  publishers.push_back(createPublisher(node, topic, qos, publisher));
  auto message = std::make_shared<audio_common_msgs::msg::AudioData>();
  return [publisher, message, publish_info](const livekit::AudioFrame& frame) {
    publish_info(frame);
    utils::writePcm16(frame.data(), message->data);
    publisher->publish(*message);
  };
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
      // One failed ROS publish must not end the reader.
      try {
        publish_(frame);
      } catch (const std::exception& error) {
        ++failures_;
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Failed to publish LiveKit audio '%s' from '%s' on ROS: %s",
                             route_.name.c_str(), route_.identity.c_str(), error.what());
      }
    }
  } catch (const std::exception& error) {
    ++failures_;
    RCLCPP_WARN(logger_, "LiveKit audio reader '%s' from '%s' failed: %s", route_.name.c_str(), route_.identity.c_str(),
                error.what());
  }
}

} // namespace ros_portal
