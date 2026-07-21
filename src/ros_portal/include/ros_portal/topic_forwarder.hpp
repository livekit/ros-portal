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

#include <livekit/audio_frame.h>
#include <livekit/data_track_frame.h>
#include <livekit/data_track_schema.h>
#include <livekit/result.h>
#include <livekit/video_frame.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/message_info.hpp>
#include <rclcpp/node_interfaces/node_base_interface.hpp>
#include <rclcpp/node_interfaces/node_clock_interface.hpp>
#include <rclcpp/node_interfaces/node_graph_interface.hpp>
#include <rclcpp/node_interfaces/node_logging_interface.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/node_interfaces/node_timers_interface.hpp>
#include <rclcpp/node_interfaces/node_topics_interface.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription_base.hpp>
#include <rclcpp/time.hpp>
#include <regex>
#include <std_msgs/msg/header.hpp>
#include <ros_portal_msgs/msg/latency_timestamps.hpp>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "ros_portal/diagnostics/diagnostics_fns.hpp"
#include "ros_portal/graph/graph_types.hpp"
#include "ros_portal/inbound_video_track.hpp"
#include "ros_portal/schema/manager.hpp"
#include "ros_portal/types.hpp"
#include "ros_portal/utils/image_conversion.hpp"
#include "ros_portal/utils/jpeg_decoder.hpp"

#ifdef BUILD_TESTING
#include <gtest/gtest_prod.h>
#endif

namespace livekit {
class RemoteDataTrack;
class RemoteTrackPublication;
class Track;
} // namespace livekit

namespace ros_portal {

/// @brief ROS type string for PCM topics routed through LiveKit audio tracks.
inline constexpr const char* kRawAudioMsgType = "foxglove_msgs/msg/RawAudio";
/// @brief ROS type string for compressed audio routed through LiveKit tracks.
inline constexpr const char* kCompressedAudioMsgType = "foxglove_msgs/msg/CompressedAudio";

/// @brief Return whether a ROS topic type can be routed as native audio.
inline bool isAudioMessageType(std::string_view type) {
  return type == kRawAudioMsgType || type == kCompressedAudioMsgType;
}

/// @brief ROS type string for sensor image topics forwarded as video tracks.
inline constexpr const char* kImageMsgType = "sensor_msgs/msg/Image";
/// @brief ROS type string for JPEG image topics decoded and forwarded as video tracks.
inline constexpr const char* kCompressedImageMsgType = "sensor_msgs/msg/CompressedImage";

/// @brief ROS topic the bridge subscribes to (and the LiveKit data-track name it
/// forwards on) for latency probes, created only when measure_latency is set.
inline constexpr const char* kLatencyTimestampTopic = "/ros_portal/latency/timestamp";
/// @brief ROS type string for latency probe messages.
inline constexpr const char* kLatencyTimestampMsgType = "ros_portal_msgs/msg/LatencyTimestamps";
/// @brief ROS topic the receiving bridge republishes inbound latency probes on.
/// Deliberately distinct from @ref kLatencyTimestampTopic so the outbound
/// subscription never re-forwards a republished probe (no cross-bridge loop).
inline constexpr const char* kLatencyTimestampRxTopic = "/ros_portal/latency/timestamp_rx";

/// @brief Default minimum subscription history depth when no publishers exist.
inline constexpr std::size_t kDefaultMinQosDepth = 1U;
/// @brief Default maximum subscription history depth after publisher aggregation.
inline constexpr std::size_t kDefaultMaxQosDepth = 25U;

class OutboundAudioTrack;
class InboundAudioTrack;

/// @brief Owns ROS topic forwarding between the ROS graph and LiveKit tracks.
///
/// TopicForwarder creates its subscriptions and publishers directly on the ROS
/// node it is given. It does not own a LiveKit room; ROS Portal keeps room
/// lifecycle at the edge and forwards inbound remote data tracks here.
class TopicForwarder {
public:
  /// @brief ROS interfaces used without retaining the enclosing node.
  struct NodeInterfaces {
    /// @brief Callback groups and the underlying ROS node handle.
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base;
    /// @brief Clock used by subscriptions and throttled logs.
    rclcpp::node_interfaces::NodeClockInterface::SharedPtr node_clock;
    /// @brief Logger used by the forwarder.
    rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr node_logging;
    /// @brief Parameters required by typed topic factories and statistics.
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_parameters;
    /// @brief Timer registry for media demand and topic statistics.
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr node_timers;
    /// @brief Publisher and subscription registry.
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics;
    /// @brief Topic graph queries and publisher QoS discovery.
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph;
  };

  /// @brief Outbound LiveKit data-track writer.
  struct DataTrackWriter {
    /// @brief Push a serialized ROS payload onto the LiveKit data track.
    ///
    /// @param payload Non-null serialized payload bytes.
    /// @param payload_size Number of bytes at @p payload.
    std::function<livekit::Result<void, std::string>(const std::uint8_t* payload, std::size_t payload_size)> try_push;
  };

  /// @brief ROS header fields sent with one outbound video frame.
  struct VideoFrameStamp {
    /// @brief ROS `header.stamp` in microseconds. Non-negative values are also
    /// sent as frame metadata `user_timestamp_us`.
    std::int64_t timestamp_us{0};
    /// @brief ROS `header.frame_id`, sent as frame metadata user data. Unset
    /// when the frame_id is too long to send.
    std::optional<std::string_view> frame_id;
  };

  /// @brief Outbound LiveKit video-track sink.
  struct VideoTrackSink {
    /// @brief Track/source width fixed at publication time.
    int width{0};
    /// @brief Track/source height fixed at publication time.
    int height{0};
    /// @brief Capture one video frame with the ROS header stamp and frame_id.
    /// @note Must consume the borrowed frame synchronously. Do not retain a
    /// reference to the frame or its pixel buffer after returning.
    std::function<void(const livekit::VideoFrame&, const VideoFrameStamp&)> capture_frame;
  };

  /// @brief Configuration for one inbound video or audio topic, matched by exact name.
  struct IncomingMediaTopic {
    /// @brief Prefix the republished ROS topic with the sender identity
    /// (config `preserve_id: true`).
    bool preserve_id{false};
  };

  /// @brief Topic forwarding options derived from ROS Portal configuration.
  struct Options {
    /// @brief Regex patterns for ROS topics forwarded to LiveKit.
    std::vector<std::regex> outgoing_topic_patterns;
    /// @brief Regex patterns for LiveKit data tracks republished on ROS.
    std::vector<std::regex> incoming_topic_patterns;
    /// @brief LiveKit video and audio tracks republished on ROS, keyed by
    /// normalized track name. Video becomes `sensor_msgs/CompressedImage` and
    /// audio becomes `foxglove_msgs/RawAudio`. Media tracks match by exact
    /// name only, never by regex.
    std::unordered_map<std::string, IncomingMediaTopic> incoming_media_topics;
    /// @brief Regex patterns for inbound tracks whose republished ROS topic
    /// name is prefixed with the publishing participant's sanitized identity
    /// (config `preserve_id: true`).
    std::vector<std::regex> preserve_id_topic_patterns;
    /// @brief Regex patterns that force best-effort subscription QoS.
    std::vector<std::regex> best_effort_qos_topic_patterns;
    /// @brief Regex patterns for outbound subscriptions that publish ROS 2
    /// topic statistics on `<topic>/statistics` (a child topic per measured topic).
    std::vector<std::regex> ros_topic_stats_topic_patterns;
    /// @brief Minimum subscription history depth when no publishers exist.
    size_t min_qos_depth{kDefaultMinQosDepth};
    /// @brief Maximum subscription history depth after publisher aggregation.
    size_t max_qos_depth{kDefaultMaxQosDepth};
    /// @brief Per-topic outbound forward-rate caps (Hz), keyed by ROS topic name.
    /// When a topic is listed, the forwarder caches the latest sample and a wall
    /// timer forwards it at `max_rate_hz` (zero-order hold), dropping intermediate
    /// samples (config `max_rate_hz`).
    std::unordered_map<std::string, double> outbound_rate_limits;
    /// @brief Per-topic outbound wire/schema encoding, keyed by ROS topic name
    /// (config `encoding`). Topics absent from the map default to
    /// @ref OutboundEncoding::Ros2Msg. Only outbound/bidirectional topics
    /// contribute entries.
    std::unordered_map<std::string, OutboundEncoding> outbound_encodings;
    /// @brief Shared graph-snapshot provider used by inbound type validation.
    TopicGraphSnapshotFn topic_snapshot;
    /// @brief Grace period before a subscription with no publishers is removed.
    std::chrono::milliseconds inactive_subscription_grace{std::chrono::seconds(30)};
    /// @brief When true, forward the typed latency probe topic and stamp T1-T4 into each
    /// ros_portal_msgs::msg::LatencyTimestamps probe (config `measure_latency`).
    bool measure_latency{false};
  };

  /// @brief Send one frame and release its published audio track on the worker.
  struct AudioTrackSink {
    std::function<void(const livekit::AudioFrame&)> capture_frame;
    std::function<void()> unpublish;
  };

  using PublishAudioTrack = std::function<AudioTrackSink(const std::string&, int, int)>;

  /// @brief LiveKit-facing callbacks needed by the forwarder.
  struct LiveKitMethods {
    /// @brief Return whether the current room session allows forwarding work.
    IsRoomAvailableFn is_room_available;
    /// @brief Create or reuse an outbound LiveKit data track for a ROS topic.
    std::function<livekit::Result<std::shared_ptr<DataTrackWriter>, std::string>(const std::string&,
                                                                                 const livekit::DataTrackSchemaId&)>
        publish_data_track;
    /// @brief Create or reuse an outbound LiveKit video track for a ROS image
    /// topic.
    std::function<livekit::Result<std::shared_ptr<VideoTrackSink>, std::string>(const std::string&, int, int)>
        publish_video_track;
    /// @brief Publish a native audio track. Returns an empty sink when the room
    /// is unavailable and throws when publishing fails.
    PublishAudioTrack publish_audio_track;
    /// @brief LiveKit schema operations owned by the embedded schema manager.
    SchemaManager::LiveKitMethods schema;
  };

  /// @brief Construct a topic forwarder from its required ROS interfaces.
  /// @param options Forwarding routes, QoS settings, and resource limits.
  /// @param node_interfaces Interfaces for ROS entities, graph queries, and logs.
  /// @param livekit_methods LiveKit operations supplied by the owner.
  /// @param diagnostics Owner-provided diagnostic registration functions.
  /// @throws std::invalid_argument when an interface or required callback is unset.
  /// @note The owner must stop external callbacks before destroying the forwarder.
  TopicForwarder(Options options, NodeInterfaces node_interfaces, LiveKitMethods livekit_methods,
                 diagnostics::DiagnosticsManagerFns diagnostics);

  /// @brief Stop inbound streams before destruction.
  ~TopicForwarder();

  /// @brief Return whether regex-based outbound graph discovery is required.
  bool needsGraphDiscovery() const;

  /// @brief Reconcile outbound subscriptions against one shared graph snapshot.
  /// @param topics Current ROS topic names and types.
  void reconcileTopics(const TopicNamesAndTypes& topics);

  /// @brief Remove subscriptions whose publishers have been absent for the
  /// configured grace period.
  /// @return True when at least one subscription was removed.
  bool reapExpiredSubscriptions();

  /// @brief Return when the next subscription becomes eligible for reaping.
  ///
  /// Lets the graph-discovery worker sleep until a pending grace period
  /// actually elapses instead of waking on a fixed interval. Only a graph
  /// event can start a grace period, so an empty result means no timed wake-up
  /// is owed.
  /// @return The earliest expiry deadline, or nullopt when no subscription is
  /// waiting out its grace period.
  std::optional<std::chrono::steady_clock::time_point> nextExpiryDeadline() const;

  /// @brief Handle a remote LiveKit data track becoming available.
  void onDataTrackPublished(std::shared_ptr<livekit::RemoteDataTrack> track);

  /// @brief Stop forwarding a remote LiveKit data track by SID.
  void onDataTrackUnpublished(const std::string& sid);

  /// @brief Check whether a normalized ROS topic is allowed inbound.
  bool isIncomingTopicAllowed(const std::string& topic_name) const;

  /// @brief Handle a remote LiveKit video track becoming subscribed.
  ///
  /// When the track name exactly matches a configured inbound topic, frames
  /// are republished as JPEG `sensor_msgs/CompressedImage` on the same topic
  /// name, with the optional participant prefix used by data tracks.
  /// @param track Subscribed remote video track.
  /// @param publisher_identity LiveKit identity of the remote publisher.
  /// @param publication Publication of @p track, used to pause it while the
  /// ROS topic has no subscribers. May be null, which disables pausing.
  /// @return True when the track is republished on ROS. False means nothing
  /// consumes the track, so the caller can unsubscribe to stop its decoding.
  bool onVideoTrackSubscribed(const std::shared_ptr<livekit::Track>& track, const std::string& publisher_identity,
                              const std::shared_ptr<livekit::RemoteTrackPublication>& publication);

  /// @brief Stop republishing a remote LiveKit video track by SID.
  void onVideoTrackUnsubscribed(const std::string& sid);

  /// @brief Admit a remote audio track whose name exactly matches an inbound topic entry.
  /// The room owner serializes admission and unsubscription callbacks.
  bool onAudioTrackSubscribed(const std::shared_ptr<livekit::Track>& track, const std::string& publisher_identity,
                              const std::shared_ptr<livekit::RemoteTrackPublication>& publication);
  /// @brief Close the inbound audio stream and release its publisher.
  void onAudioTrackUnsubscribed(const std::string& sid);
  /// @brief Discard pending audio when the connection loses transport.
  void discardOutboundAudio();

private:
#ifdef BUILD_TESTING
  FRIEND_TEST(TopicForwarderTest, QoSDefaultsToMinDepthBestEffortVolatile);
  FRIEND_TEST(TopicForwarderTest, QoSUsesReliableTransientLocalWhenAllPublishersMatch);
  FRIEND_TEST(TopicForwarderTest, QoSFallsBackForMixedPolicies);
  FRIEND_TEST(TopicForwarderTest, QoSBestEffortOverrideWins);
  FRIEND_TEST(TopicForwarderTest, TypeResolutionWorksBeforeAndAfterLocalEndpointAppears);
  FRIEND_TEST(TopicForwarderTest, TypeResolutionFallsBackWhenSnapshotProviderReturnsNull);
  FRIEND_TEST(TopicForwarderTest, DiagnosticsWarnsAfterInboundSchemaValidationFailure);
  FRIEND_TEST(TopicForwarderTest, InboundTrackDoesNotBlockLocalOutboundForwardingOrEcho);
  FRIEND_TEST(TopicForwarderTest, DiagnosticsReportOutboundInventoryAndPushFailures);
  FRIEND_TEST(TopicForwarderTest, DiagnosticsReportInboundRejectionsAndStoppedReaders);
  FRIEND_TEST(TopicForwarderTest, InboundVideoPublishesJpegOnTrackTopic);
  FRIEND_TEST(TopicForwarderTest, InboundVideoPreserveIdPrefixesTopic);
  FRIEND_TEST(TopicForwarderTest, InboundVideoNamingMatchesDataTracks);
  FRIEND_TEST(TopicForwarderTest, InboundVideoIgnoresTracksWithoutExactMatch);
  FRIEND_TEST(TopicForwarderTest, InboundVideoUsesSenderStampAndFrameId);
  FRIEND_TEST(TopicForwarderTest, InboundVideoFallsBackToLocalStampAndTrackFrameId);
  FRIEND_TEST(TopicForwarderTest, InboundVideoUnsubscribeStopsReaderAndPublisher);
  FRIEND_TEST(TopicForwarderTest, InboundVideoPublisherIsTreatedAsInboundPublication);
  FRIEND_TEST(TopicForwarderTest, InboundVideoCountsEncodeFailures);
  FRIEND_TEST(TopicForwarderTest, InboundVideoSkipsEncodingWithoutSubscribers);
  FRIEND_TEST(TopicForwarderTest, InboundVideoPausesWithoutSubscribersAndResumes);
  FRIEND_TEST(TopicForwarderTest, OutboundCompressedImageSkipsNonJpegFormats);
  FRIEND_TEST(TopicForwarderTest, OutboundRawAndCompressedImagesHaveDistinctTrackNames);
#endif

  /// @brief Resolve the ROS type for an inbound LiveKit track.
  ///
  /// An existing local graph type takes precedence so conflicting remote
  /// metadata is rejected during schema validation. When no local endpoint has
  /// advertised the topic yet, the schema name supplies the candidate type;
  /// validation still requires its exact definition to render locally.
  ///
  /// @param track_name LiveKit track name mapped to the local ROS topic.
  /// @param schema Schema metadata advertised by the remote track, if any.
  /// @return Candidate ROS message type, or std::nullopt when neither the graph
  /// nor the schema supplies one.
  std::optional<std::string> resolveInboundRosTopicType(const std::string& track_name,
                                                        const std::optional<livekit::DataTrackSchemaId>& schema) const;

  /// @brief Determine subscription QoS for a ROS topic.
  rclcpp::QoS determineQoS(const std::string& topic_name) const;

  /// @brief Create the appropriate ROS subscriber for @p topic_type.
  void createSubscriber(const std::string& topic_name, const std::string& topic_type);
  /// @brief Subscribe to RawAudio or CompressedAudio (Opus) and enqueue it for native audio capture.
  void createAudioSubscriber(const std::string& topic_name, std::string_view topic_type);
  /// @brief Refresh source presence even when the topic name and type list is unchanged.
  void refreshAudioPublishers();
  /// @brief Stop all outbound and inbound audio workers.
  void stopAudioTracks();
  /// @brief Pause or resume inbound audio according to ROS demand.
  void updateInboundAudioDemand();
  /// @brief Check whether an active inbound audio reader owns a ROS topic.
  bool isReservedAudioTopic(const std::string& topic);
  /// @brief Check whether a sample originated from an audio reader.
  bool isInboundAudioPublication(const rmw_gid_t& gid);
  /// @brief Report audio inventory and return whether an admitted reader stopped.
  bool populateAudioStatus(diagnostic_updater::DiagnosticStatusWrapper& status);

  /// @brief Subscribe to a serialized ROS topic and forward CDR to LiveKit.
  void createDataSubscriber(const std::string& topic_name, const std::string& topic_type);
  /// @brief Subscribe to a ROS image topic and forward frames to LiveKit.
  void createImageSubscriber(const std::string& topic_name);
  /// @brief Subscribe to a JPEG `sensor_msgs/CompressedImage` topic, decode
  /// each frame, and forward it to a LiveKit video track.
  void createCompressedImageSubscriber(const std::string& topic_name);
  /// @brief Return whether a ROS sample originated from an inbound LiveKit
  /// publisher owned by this forwarder.
  bool isInboundPublication(const rclcpp::MessageInfo& message_info);

  /// @brief Stream returned after subscribing to an inbound LiveKit data track.
  struct RemoteDataTrackStream {
    /// @brief Read the next frame. Returns false when the stream ends.
    std::function<bool(livekit::DataTrackFrame&)> read;
    /// @brief Close the stream and unblock any pending read.
    std::function<void()> close;
    /// @brief Optional terminal error message after read returns false.
    std::function<std::optional<std::string>()> terminal_error;
  };

  /// @brief Metadata and subscribe hook for an inbound LiveKit data track.
  struct RemoteDataTrackDescriptor {
    /// @brief LiveKit track SID used to correlate publish/unpublish events.
    std::string sid;
    /// @brief LiveKit track name, typically encoding the ROS topic suffix.
    std::string track_name;
    /// @brief LiveKit participant identity of the remote publisher.
    std::string publisher_identity;
    /// @brief Schema ID advertised on the remote data track.
    std::optional<livekit::DataTrackSchemaId> schema;
    /// @brief Frame encoding advertised on the remote data track.
    std::optional<livekit::DataTrackFrameEncoding> frame_encoding;
    /// @brief Subscribe to the remote track and return a readable stream.
    std::function<livekit::Result<std::shared_ptr<RemoteDataTrackStream>, std::string>()> subscribe;
  };

  /// @brief Build a descriptor from a remote LiveKit data track.
  static RemoteDataTrackDescriptor createRemoteDataTrackDescriptor(std::shared_ptr<livekit::RemoteDataTrack> track);

  /// @brief Handle an inbound LiveKit data track descriptor.
  void onDataTrackPublished(RemoteDataTrackDescriptor descriptor);

  /// @brief Metadata and subscribe hook for an inbound LiveKit video track.
  struct RemoteVideoTrackDescriptor {
    /// @brief LiveKit track SID used to correlate subscribe/unsubscribe events.
    std::string sid;
    /// @brief LiveKit track name, typically the source ROS image topic.
    std::string track_name;
    /// @brief LiveKit participant identity of the remote publisher.
    std::string publisher_identity;
    /// @brief Open a decoded I420 frame stream for the track.
    std::function<livekit::Result<std::shared_ptr<InboundVideoTrack::Stream>, std::string>()> subscribe;
    /// @brief Enable or disable delivery of the track. Unset disables pausing.
    std::function<bool(bool)> set_enabled;
  };

  /// @brief Build a descriptor from a subscribed remote LiveKit video track.
  static RemoteVideoTrackDescriptor createRemoteVideoTrackDescriptor(
      std::shared_ptr<livekit::Track> track, const std::string& publisher_identity,
      std::shared_ptr<livekit::RemoteTrackPublication> publication);

  /// @brief Pause or resume each inbound video track to match ROS demand.
  void updateInboundVideoDemand();

  /// @brief Handle an inbound LiveKit video track descriptor.
  /// @return True when the track is republished on ROS.
  bool onVideoTrackSubscribed(const RemoteVideoTrackDescriptor& descriptor);

  /// @brief Resolve the ROS topic for an inbound video track.
  /// @return Normalized topic name with the optional participant prefix, or
  /// std::nullopt when the track has no exact inbound topic match or its name
  /// cannot become a ROS topic.
  std::optional<std::string> resolveInboundVideoTopic(const RemoteVideoTrackDescriptor& descriptor);

  /// @brief Per-topic state for outbound ROS image forwarding.
  struct ImageTopicState {
    /// @brief Serializes frames of this topic. Held while converting and
    /// capturing, so other outbound topics are not blocked by image work.
    std::mutex mutex;
    /// @brief LiveKit video track name for this topic.
    std::string track_name;
    /// @brief LiveKit video sink lazily created on the first frame.
    std::shared_ptr<VideoTrackSink> sink;
    /// @brief Builds LiveKit frames with the fewest pixel copies (raw images).
    utils::ImageFrameBuilder frame_builder;
    /// @brief Decodes JPEG frames. Set only for compressed image topics.
    std::unique_ptr<utils::JpegDecoder> jpeg_decoder;
  };

  /// @brief Create the per-topic state and ROS subscription for an outbound
  /// video topic. The LiveKit track keeps the full ROS topic name.
  template <typename MessageT, typename CallbackT>
  void subscribeVideoTopic(const std::string& topic_name, const char* topic_type, bool compressed,
                           CallbackT&& callback);
  /// @brief Return the state of an outbound video topic, or null once reaped.
  std::shared_ptr<ImageTopicState> findImageTopicState(const std::string& topic_name);
  /// @brief Create the LiveKit video sink on the first frame and reject frames
  /// whose size differs from it. Must be called with @p state's mutex held.
  /// @return True when @p state has a sink that accepts @p width x @p height.
  bool ensureVideoSinkLocked(ImageTopicState& state, const std::string& topic_name, int width, int height,
                             const std::string& source_format);
  /// @brief Build the stamp and frame_id metadata for one outbound frame.
  /// @param header ROS header that must outlive the returned value.
  VideoFrameStamp makeVideoFrameStamp(const std_msgs::msg::Header& header, const std::string& topic_name);

  /// @brief Per-topic state for outbound serialized ROS forwarding.
  struct DataTopicState {
    /// @brief LiveKit data writer lazily created on the first forwarded sample.
    std::shared_ptr<DataTrackWriter> writer;
    /// @brief Outbound wire/schema encoding for this topic (config `encoding`).
    OutboundEncoding encoding{OutboundEncoding::Ros2Msg};
    /// @brief Optional outbound forward-rate cap (Hz) from config `max_rate_hz`.
    /// When set, samples arriving faster than the cap are dropped on arrival,
    /// mirroring ros-tooling/topic_tools `throttle messages`.
    std::optional<double> max_rate_hz;
    /// @brief Minimum interval between forwarded samples, derived from
    /// @ref max_rate_hz (`1 / max_rate_hz`). Unset for uncapped topics.
    std::optional<rclcpp::Duration> min_period;
    /// @brief Timestamp of the most recently forwarded sample. Unset until the
    /// first sample is forwarded; used to decide whether a full period has
    /// elapsed for the next arrival.
    std::optional<rclcpp::Time> last_forward_time;
  };

  /// @brief Outbound ROS subscription plus discovery lifecycle metadata.
  struct OutboundSubscription {
    /// @brief ROS subscription handle used to inspect matched publishers.
    rclcpp::SubscriptionBase::SharedPtr handle;
    /// @brief First observation of zero matched publishers for the topic.
    std::optional<std::chrono::steady_clock::time_point> publishers_absent_since;
  };

  /// @brief Per-track state for inbound LiveKit-to-ROS data forwarding.
  struct InboundDataTrackState {
    /// @brief LiveKit track SID used for teardown and logging.
    std::string sid;
    /// @brief LiveKit track name from the publish event.
    std::string track_name;
    /// @brief LiveKit participant identity of the remote publisher.
    std::string publisher_identity;
    /// @brief Resolved ROS topic name receiving republished payloads.
    std::string ros_topic_name;
    /// @brief Resolved ROS message type for the inbound publisher.
    std::string ros_topic_type;
    /// @brief Wire encoding used to decode each inbound frame.
    livekit::DataTrackFrameEncoding frame_encoding{livekit::DataTrackFrameEncoding::Cdr};
    /// @brief Generic ROS publisher emitting serialized inbound frames.
    rclcpp::GenericPublisher::SharedPtr publisher;
    /// @brief LiveKit stream read by the inbound forwarding thread.
    std::shared_ptr<RemoteDataTrackStream> stream;
    /// @brief Background thread that reads the LiveKit stream and publishes
    /// on ROS.
    std::thread thread;
    /// @brief Set to stop the inbound read loop during teardown.
    std::atomic_bool stop{false};
    /// @brief True while the background reader thread is executing.
    std::atomic_bool reader_thread_alive{false};
    /// @brief When true this is the typed latency probe track: frames are
    /// deserialized to LatencyTimestamps, stamped with T3/T4, and republished
    /// via @ref latency_rx_pub_ instead of the generic publisher.
    bool is_latency{false};
  };

  /// @brief Mutable counters and metadata published by the diagnostic task.
  struct DiagnosticState {
    /// @brief Count of outbound forwarding failures, aggregating LiveKit writer push
    /// rejections, ROS-to-JSON conversion failures, and ROS subscription creation
    /// failures. Every occurrence is logged with its specific cause.
    std::atomic<std::uint64_t> outbound_failures{0};
    /// @brief Count of inbound track and frame failures, aggregating tracks rejected
    /// because no ROS type was available, because they did not match the configured
    /// topic patterns, or because ROS topic name resolution failed, frames that failed
    /// ROS publication, JSON frames that could not be decoded, empty CDR payloads
    /// dropped, and streams that ended with a terminal error. Every occurrence is
    /// logged with its specific cause.
    std::atomic<std::uint64_t> inbound_failures{0};
    /// @brief Inbound video frame counters shared by all inbound video tracks.
    /// Frame failures are added to the `inbound.failures` diagnostic field.
    InboundVideoTrack::Counters inbound_video;
  };

  /// @brief Ensure the outbound LiveKit data-track writer for @p state exists,
  /// creating it lazily on first use. Must be called with @ref
  /// outbound_topics_mutex_ held.
  /// @param topic_name ROS topic name used for the LiveKit track.
  /// @param topic_type ROS message type used for schema metadata.
  /// @param state Per-topic state that stores the lazily created writer.
  /// @return true if a valid writer is available on @p state.
  bool ensureWriterLocked(const std::string& topic_name, const std::string& topic_type, DataTopicState& state);

  /// @brief Read LiveKit data frames and publish them on the mapped ROS topic.
  void readInboundDataTrack(const std::shared_ptr<InboundDataTrackState>& state);
  /// @brief Stop and join all active inbound LiveKit data track readers.
  void stopAllInboundDataTracks();
  /// @brief Stop and join all active inbound LiveKit video track readers.
  void stopAllInboundVideoTracks();
  /// @brief Populate the topic-forwarder diagnostic status.
  void populateStatus(diagnostic_updater::DiagnosticStatusWrapper& status);

  /// @brief Wire up the typed latency probe path (subscription + republisher).
  /// Called at construction only when @ref TopicForwarderOptions::measure_latency
  /// is set.
  void setupLatencyMeasurement();
  /// @brief Handle an inbound LiveKit latency probe track: deserialize, stamp
  /// T3/T4, and republish on @ref kLatencyTimestampRxTopic.
  void handleInboundLatencyTrack(const RemoteDataTrackDescriptor& descriptor);
  /// @brief Read latency probe frames, stamp T3/T4, and republish (typed).
  void readInboundLatencyTrack(std::shared_ptr<InboundDataTrackState> state);

  /// @brief Forwarding configuration supplied at construction.
  Options options_;
  /// @brief Interfaces retained until all callbacks and reader workers stop.
  /// These do not retain shared ownership of the enclosing ROS Portal node.
  NodeInterfaces node_interfaces_;
  /// @brief Stateful ROS/LiveKit schema registration and validation component.
  SchemaManager schema_manager_;
  /// @brief LiveKit publish callbacks supplied by ROS Portal.
  LiveKitMethods livekit_methods_;
  /// @brief ROS Portal-owned diagnostics functions used to (de)register the task.
  diagnostics::DiagnosticsManagerFns diagnostics_;
  /// @brief Reentrant callback group for outbound ROS subscriptions.
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  /// @brief Mutually exclusive callback group for audio subscriptions, so chunks of a stream stay in order.
  rclcpp::CallbackGroup::SharedPtr audio_callback_group_;
  /// @brief Logger borrowed from the ROS node.
  rclcpp::Logger logger_;
  /// @brief Clock used for throttled logging in subscription callbacks.
  rclcpp::Clock::SharedPtr clock_;
  /// @brief Protects outbound subscriptions and topic state during setup,
  /// teardown, and subscription callbacks.
  mutable std::mutex outbound_topics_mutex_;
  /// @brief Outbound ROS subscriptions keyed by topic name.
  std::unordered_map<std::string, OutboundSubscription> subscriptions_;
  /// @brief Outbound image-topic state keyed by ROS topic name. Shared so a
  /// running callback keeps its state alive while the entry is reaped.
  std::unordered_map<std::string, std::shared_ptr<ImageTopicState>> image_topic_states_;
  /// @brief Outbound audio state protected by outbound_topics_mutex_.
  std::unordered_map<std::string, std::shared_ptr<OutboundAudioTrack>> outbound_audio_tracks_;
  /// @brief Outbound-matched audio topics, kept after a reap so a returning source resubscribes.
  std::unordered_set<std::string> outbound_audio_topics_;
  /// @brief Protects admitted audio readers and their recently retired writer GIDs.
  std::mutex inbound_audio_mutex_;
  std::unordered_map<std::string, std::shared_ptr<InboundAudioTrack>> inbound_audio_tracks_;
  std::vector<std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>> retired_audio_gids_;
  std::atomic<std::uint64_t> audio_rejected_{0};
  std::atomic<std::uint64_t> audio_dropped_{0};
  std::atomic<std::uint64_t> audio_publish_failures_{0};
  std::atomic<std::uint64_t> audio_capture_failures_{0};
  std::atomic<std::uint64_t> audio_stream_failures_{0};

  /// @brief Outbound data-topic state keyed by ROS topic name.
  std::unordered_map<std::string, DataTopicState> data_topic_states_;
  /// @brief Protects inbound data track state during setup and teardown.
  std::mutex inbound_data_track_states_mutex_;
  /// @brief Active inbound LiveKit data tracks keyed by track SID.
  std::unordered_map<std::string, std::shared_ptr<InboundDataTrackState>> inbound_data_track_states_;
  /// @brief ROS topic names reserved by inbound LiveKit data tracks.
  std::unordered_set<std::string> inbound_ros_topic_names_;
  /// @brief Protects @ref inbound_video_tracks_. Never held while joining a
  /// reader thread.
  mutable std::mutex inbound_video_tracks_mutex_;
  /// @brief Active inbound LiveKit video tracks keyed by track SID. Shared so
  /// the demand timer can use a track outside the lock.
  std::unordered_map<std::string, std::shared_ptr<InboundVideoTrack>> inbound_video_tracks_;
  /// @brief Periodic pause/resume check. The graph manager skips snapshots
  /// whose topic list did not change, so it does not report new subscribers
  /// on an existing topic.
  rclcpp::TimerBase::SharedPtr media_demand_timer_;
  /// @brief Mutable state owned exclusively for diagnostics reporting.
  DiagnosticState diagnostic_state_;
  /// @brief Typed republisher for inbound latency probes, created only when
  /// @ref TopicForwarderOptions::measure_latency is set; null otherwise.
  rclcpp::Publisher<ros_portal_msgs::msg::LatencyTimestamps>::SharedPtr latency_rx_pub_;
  /// @brief Outbound LiveKit data-track writer for latency probes, created
  /// lazily on the first probe. Guarded by @ref latency_writer_mutex_.
  std::shared_ptr<DataTrackWriter> latency_writer_;
  /// @brief Protects lazy creation of @ref latency_writer_.
  std::mutex latency_writer_mutex_;
};

} // namespace ros_portal
