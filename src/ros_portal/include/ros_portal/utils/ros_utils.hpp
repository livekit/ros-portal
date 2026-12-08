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

#include <rmw/types.h>

#include <array>
#include <builtin_interfaces/msg/time.hpp>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <rclcpp/logger.hpp>
#include <rclcpp/node_interfaces/node_graph_interface.hpp>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "ros_portal/utils/topic_matcher.hpp"
#include "ros_portal_config/config/config_parser.hpp"

namespace ros_portal::utils {

/// @brief Convert a nonnegative microsecond timestamp to a ROS time.
/// @param timestamp_us Timestamp in microseconds (for example, sender `user_timestamp_us`).
/// @return ROS time, or std::nullopt when the seconds exceed the signed 32-bit range.
[[nodiscard]] std::optional<builtin_interfaces::msg::Time> toRosTime(std::uint64_t timestamp_us);

/// @brief Read a non-empty environment variable.
///
/// Returns std::nullopt when the variable is unset or set to an empty string.
///
/// @param name Environment variable name.
/// @return Environment variable value, or std::nullopt when absent.
std::optional<std::string> environmentVariable(const char* name);

/// @brief Normalize a LiveKit track name into an absolute ROS topic path.
///
/// Returns std::nullopt for empty input, preserves names that already start
/// with '/', and prefixes '/' for all other names.
///
/// Examples:
/// - "camera/image" -> "/camera/image"
/// - "/camera/image" -> "/camera/image"
/// - "" -> std::nullopt
///
/// @param track_name LiveKit track name to normalize.
/// @return Normalized ROS topic path, or std::nullopt when @p track_name is
/// empty.
std::optional<std::string> normalizeTrackTopicName(const std::string& track_name);

/// @brief Convert an arbitrary identity token into a ROS-safe name token.
///
/// Keeps ASCII alphanumeric and '_' characters, replaces all other characters
/// with '_', and prefixes '_' when the first character is a digit.
///
/// Examples:
/// - "ros_portal_test_a" -> "ros_portal_test_a"
/// - "ros-portal-test.a" -> "ros_portal_test_a"
/// - "1robot" -> "_1robot"
/// - "" -> std::nullopt
///
/// @param token Participant identity or arbitrary token.
/// @return Sanitized token, or std::nullopt when @p token is empty.
std::optional<std::string> sanitizeRosNameToken(const std::string& token);

/// @brief Convert a LiveKit data track name into the local ROS topic path.
///
/// Returns std::nullopt for empty input or a track name that normalizes to '/'.
///
/// @param track_name LiveKit data track name to convert.
/// @return Normalized ROS topic path, or std::nullopt when @p track_name is
/// invalid.
std::optional<std::string> liveKitToRosTopicName(const std::string& track_name);

/// @brief Convert a LiveKit data track name into a participant-prefixed ROS
/// topic path.
/// @param participant_identity LiveKit identity of the publishing participant.
/// @param track_name LiveKit data track name to convert.
/// @return Prefixed ROS topic path, or std::nullopt when either input is invalid.
std::optional<std::string> liveKitToRosTopicName(const std::string& participant_identity,
                                                 const std::string& track_name);

void logPatternCompileErrors(const std::vector<PatternCompileError>& errors, const rclcpp::Logger& logger);

/// @brief Builtin default ROS Portal config, applied when no `config_path` is
/// provided. Forwards all topics bidirectionally. Kept in sync with the
/// installed `config/all_topics.yaml` example (verified by unit test).
inline constexpr const char* kDefaultConfigYaml = R"(ros_portal:
  version: "0.0.1"

  topics:
    - topic: ".*"
      direction: "bidirectional"
)";

/// @brief Parse the ROS Portal config from @p path, or fall back to the builtin
/// default (@ref kDefaultConfigYaml) that forwards all topics when @p path is
/// empty.
/// @param path Filesystem path to a config YAML, or empty to use the default.
/// @param logger Logger for parse diagnostics.
/// @return Parsed config, or std::nullopt on failure.
std::optional<ros_portal_config::RosPortalConfig> parseRosPortalConfig(const std::filesystem::path& path,
                                                                       const rclcpp::Logger& logger);

/// @brief Collect ROS-to-LiveKit topic patterns for the DataTrack forwarding
/// path. Topics flagged `latched` are excluded because they are handled by the
/// LatchedTopicForwarder over RPC instead (see @ref latchedOutboundTopics).
std::vector<std::string> outgoingTopicPatterns(const std::vector<ros_portal_config::TopicConfig>& topics);

/// @brief Collect LiveKit-to-ROS topic patterns for the DataTrack forwarding
/// path. Topics flagged `latched` are excluded because they are handled by the
/// LatchedTopicForwarder over RPC instead (see @ref latchedInboundTopics).
std::vector<std::string> incomingTopicPatterns(const std::vector<ros_portal_config::TopicConfig>& topics);

/// @brief Collect topic patterns for inbound topics that request identity
/// prefixing.
/// @param topics The configured topics.
/// @return Vector of topic patterns for inbound topics that request identity
/// prefixing.
std::vector<std::string> preserveIdTopicPatterns(const std::vector<ros_portal_config::TopicConfig>& topics);

/// @brief Collect per-topic outbound forward-rate caps.
///
/// Maps ROS topic name -> maximum forward rate in Hz for every 'out'/'bidirectional'
/// topic that sets a positive `max_rate_hz` in the config. Keyed by the verbatim
/// configured topic name (literal match, not regex).
///
/// @param topics The configured topics.
/// @return Map of ROS topic name to maximum outbound forward rate (Hz).
std::unordered_map<std::string, double> outboundRateLimits(const std::vector<ros_portal_config::TopicConfig>& topics);

/// @brief Collect literal ROS topic names for outbound latched topics.
///
/// Every 'out'/'bidirectional' topic flagged `latched` in the config. These are
/// forwarded to peers over the RPC push-with-ack path (LatchedTopicForwarder)
/// rather than as LiveKit DataTracks. Keyed by the verbatim configured topic
/// name (literal match, not regex), mirroring `outboundRateLimits`.
///
/// @param topics The configured topics.
/// @return Set of ROS topic names to forward as latched state.
std::unordered_set<std::string> latchedOutboundTopics(const std::vector<ros_portal_config::TopicConfig>& topics);

/// @brief Collect normalized ROS topic names for inbound latched topics.
///
/// Every 'in'/'bidirectional' topic flagged `latched` in the config. ROS Portal
/// accepts a latched-state RPC only for topics in this set and republishes them
/// on a TRANSIENT_LOCAL publisher. Keyed by normalized ROS topic name, mirroring
/// `incomingTopicTypes`.
///
/// @param topics The configured topics.
/// @return Set of normalized ROS topic names accepted as inbound latched state.
std::unordered_set<std::string> latchedInboundTopics(const std::vector<ros_portal_config::TopicConfig>& topics);

/// @brief ROS topic carrying statistics measured for @p topic_name.
///
/// rclcpp defaults every subscription to the single global '/statistics'
/// stream, interleaving measurements for every monitored topic. ROS Portal
/// instead gives each measured topic its own child stream, so a consumer can
/// subscribe to the statistics for exactly the topic it cares about.
///
/// Examples:
/// - "/turtle1/pose" -> "/turtle1/pose/statistics"
/// - "/odom" -> "/odom/statistics"
///
/// @param topic_name Absolute ROS topic being measured.
/// @return Statistics topic for @p topic_name.
std::string rosTopicStatisticsTopic(const std::string& topic_name);

/// @brief Return whether @p topic_name is itself a statistics stream.
///
/// Statistics topics are ordinary ROS topics, so a broad outbound pattern such
/// as `.*` matches them too. Measuring them would publish statistics about the
/// statistics, one level deeper on every discovery pass, so callers use this to
/// exclude them.
///
/// @param topic_name Absolute ROS topic name.
/// @return True when @p topic_name names a statistics stream.
bool isRosTopicStatisticsTopic(const std::string& topic_name);

/// @brief Return whether a topic is an rmw buffer transport topic.
///
/// On Lyrical, rmw_fastrtps creates the hidden topic `<topic>/_buf_<backend>`,
/// for example `/camera/image_raw/_buf_cpu`, for each publisher of a message
/// with buffer fields such as `uint8[]`. It carries the same samples as
/// `<topic>`, so forwarding it too would duplicate the stream.
///
/// @param topic_name Absolute ROS topic name.
/// @return True when the last segment of @p topic_name starts with `_buf_`.
bool isRmwBufferTopic(const std::string& topic_name);

/// @brief Hidden topic suffix of the writer that rmw_fastrtps on Lyrical adds
/// for each typed publisher of a message with buffer fields.
inline constexpr char kRmwCpuBufferTopicSuffix[] = "/_buf_cpu";

/// @brief Return the endpoint GIDs in @p after that are not in @p before.
/// @param before Endpoints of a topic before the caller created its own.
/// @param after Endpoints of the same topic afterwards.
/// @return GIDs of the endpoints that the caller added, plus any other new ones.
std::vector<std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>> newEndpointGids(
    const std::vector<rclcpp::TopicEndpointInfo>& before, const std::vector<rclcpp::TopicEndpointInfo>& after);

} // namespace ros_portal::utils
