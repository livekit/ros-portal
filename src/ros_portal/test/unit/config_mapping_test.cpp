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

#include "ros_portal/utils/config_mapping.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <rclcpp/logger.hpp>
#include <string>
#include <vector>

#include "ros_portal/utils/topic_matcher.hpp"

namespace ros_portal::utils {
namespace {

namespace bc = ::ros_portal_config;

bc::TopicConfig makeTopic(const std::string& topic, bc::Direction direction) {
  bc::TopicConfig config;
  config.topic = topic;
  config.direction = direction;
  return config;
}

rclcpp::Logger testLogger() { return rclcpp::get_logger("config_mapping_test"); }

TEST(ConfigMappingTest, TopicForwarderOptionsCompilesPatternsAndWiresQos) {
  std::vector<bc::TopicConfig> topics;
  topics.push_back(makeTopic("/camera/image", bc::Direction::Out));
  topics.push_back(makeTopic("/teleop_cmd", bc::Direction::In));

  bc::TopicConfig rate_capped = makeTopic("/odom", bc::Direction::Bidirectional);
  rate_capped.max_rate_hz = 10.0;
  topics.push_back(rate_capped);

  const auto options = topicForwarderOptions(topics, /*enable_all_ros_topic_stats=*/false,
                                             /*min_qos_depth=*/2, /*max_qos_depth=*/8,
                                             /*best_effort_qos_topics=*/{"/camera/.*"}, testLogger());

  // Outgoing = out + bidirectional; incoming = in + bidirectional.
  EXPECT_EQ(options.outgoing_topic_patterns.size(), 2U);
  EXPECT_EQ(options.incoming_topic_patterns.size(), 2U);
  EXPECT_EQ(options.best_effort_qos_topic_patterns.size(), 1U);
  EXPECT_EQ(options.min_qos_depth, 2U);
  EXPECT_EQ(options.max_qos_depth, 8U);

  EXPECT_TRUE(matchesAnyPattern("/camera/image", options.outgoing_topic_patterns));
  EXPECT_TRUE(matchesAnyPattern("/odom", options.outgoing_topic_patterns));
  EXPECT_TRUE(matchesAnyPattern("/odom", options.incoming_topic_patterns));
  EXPECT_TRUE(matchesAnyPattern("/camera/image", options.best_effort_qos_topic_patterns));

  ASSERT_EQ(options.outbound_rate_limits.count("/odom"), 1U);
  EXPECT_DOUBLE_EQ(options.outbound_rate_limits.at("/odom"), 10.0);
}

TEST(ConfigMappingTest, TopicForwarderOptionsMapsOutboundEncodings) {
  std::vector<bc::TopicConfig> topics;

  // Default encoding (ros2msg) for an outbound topic.
  topics.push_back(makeTopic("/odom", bc::Direction::Out));

  bc::TopicConfig json_topic = makeTopic("/diagnostics", bc::Direction::Out);
  json_topic.encoding = bc::Encoding::Jsonschema;
  topics.push_back(json_topic);

  bc::TopicConfig idl_topic = makeTopic("/state", bc::Direction::Bidirectional);
  idl_topic.encoding = bc::Encoding::Ros2idl;
  topics.push_back(idl_topic);

  // Inbound-only topics do not contribute an outbound encoding.
  bc::TopicConfig inbound = makeTopic("/teleop", bc::Direction::In);
  inbound.encoding = bc::Encoding::Jsonschema;
  topics.push_back(inbound);

  const auto options = topicForwarderOptions(topics, false, 1, 10, {}, testLogger());

  ASSERT_EQ(options.outbound_encodings.count("/odom"), 1U);
  EXPECT_EQ(options.outbound_encodings.at("/odom"), OutboundEncoding::Ros2Msg);
  ASSERT_EQ(options.outbound_encodings.count("/diagnostics"), 1U);
  EXPECT_EQ(options.outbound_encodings.at("/diagnostics"), OutboundEncoding::JsonSchema);
  ASSERT_EQ(options.outbound_encodings.count("/state"), 1U);
  EXPECT_EQ(options.outbound_encodings.at("/state"), OutboundEncoding::Ros2Idl);
  EXPECT_EQ(options.outbound_encodings.count("/teleop"), 0U);
}

TEST(ConfigMappingTest, TopicForwarderOptionsRoutesPreserveId) {
  bc::TopicConfig topic = makeTopic("/remote/state", bc::Direction::In);
  topic.preserve_id = true;

  const auto options = topicForwarderOptions({topic}, /*enable_all_ros_topic_stats=*/false,
                                             /*min_qos_depth=*/1, /*max_qos_depth=*/10,
                                             /*best_effort_qos_topics=*/{}, testLogger());

  EXPECT_TRUE(matchesAnyPattern("/remote/state", options.preserve_id_topic_patterns));
}

TEST(ConfigMappingTest, IncomingVideoTopicsUseExactInboundNames) {
  std::vector<bc::TopicConfig> topics;
  topics.push_back(makeTopic("/front_cam/image_raw", bc::Direction::In));
  topics.push_back(makeTopic("rear_cam/image_raw", bc::Direction::Bidirectional));
  topics.push_back(makeTopic("/camera/.*", bc::Direction::In));
  topics.push_back(makeTopic("/outbound_cam", bc::Direction::Out));
  bc::TopicConfig preserved = makeTopic("/arm_cam", bc::Direction::In);
  preserved.preserve_id = true;
  topics.push_back(preserved);
  bc::TopicConfig latched = makeTopic("/map", bc::Direction::In);
  latched.latched = true;
  topics.push_back(latched);

  const auto options = topicForwarderOptions(topics, false, 1, 10, {}, testLogger());
  const auto& video_topics = options.incoming_video_topics;

  // Inbound and bidirectional entries, normalized but never expanded as regex.
  EXPECT_EQ(video_topics.size(), 4U);
  EXPECT_EQ(video_topics.count("/front_cam/image_raw"), 1U);
  EXPECT_EQ(video_topics.count("/rear_cam/image_raw"), 1U);
  EXPECT_EQ(video_topics.count("/camera/.*"), 1U);
  ASSERT_EQ(video_topics.count("/arm_cam"), 1U);
  EXPECT_TRUE(video_topics.at("/arm_cam").preserve_id);
  EXPECT_FALSE(video_topics.at("/front_cam/image_raw").preserve_id);
  EXPECT_EQ(video_topics.count("/outbound_cam"), 0U);
  EXPECT_EQ(video_topics.count("/map"), 0U);
}

TEST(ConfigMappingTest, AudioRoutesUseExactNamesAndPreserveDirectionAndIdentity) {
  bc::TopicConfig receive = makeTopic("operator/mic", bc::Direction::In);
  receive.preserve_id = true;
  receive.audio = true;
  bc::TopicConfig send = makeTopic("/robot/mic", bc::Direction::Out);
  send.audio = true;
  send.enable_ros_topic_stats = true;
  const auto options = topicForwarderOptions({receive, send}, false, 1, 10, {}, testLogger());
  EXPECT_TRUE(options.incoming_video_topics.empty());
  EXPECT_TRUE(options.incoming_topic_patterns.empty());
  EXPECT_TRUE(options.outgoing_topic_patterns.empty());
  ASSERT_EQ(options.audio_routes.size(), 2U);
  const auto& in = options.audio_routes.at("/operator/mic");
  EXPECT_TRUE(in.inbound);
  EXPECT_FALSE(in.outbound);
  EXPECT_TRUE(in.preserve_id);
  EXPECT_TRUE(options.audio_routes.at("/robot/mic").outbound);
  EXPECT_TRUE(matchesAnyPattern("/robot/mic", options.ros_topic_stats_topic_patterns));
}

TEST(ConfigMappingTest, LatchedTopicsAreSplitOffFromDataTrackPatterns) {
  bc::TopicConfig latched = makeTopic("/tf_static", bc::Direction::Out);
  latched.latched = true;

  const auto topics = std::vector<bc::TopicConfig>{latched, makeTopic("/tf", bc::Direction::Out)};

  const auto topic_options = topicForwarderOptions(topics, false, 1, 10, {}, testLogger());
  const auto latched_options = latchedTopicForwarderOptions(topics, false);

  // Latched topic is handled over RPC, not on the DataTrack path.
  EXPECT_FALSE(matchesAnyPattern("/tf_static", topic_options.outgoing_topic_patterns));
  EXPECT_TRUE(matchesAnyPattern("/tf", topic_options.outgoing_topic_patterns));
  EXPECT_EQ(latched_options.outbound_topics.count("/tf_static"), 1U);
  EXPECT_TRUE(latched_options.inbound_topics.empty());
}

TEST(ConfigMappingTest, LatchedInboundTopicsAreNormalized) {
  bc::TopicConfig latched = makeTopic("tf_static", bc::Direction::In); // no leading slash
  latched.latched = true;

  const auto latched_options = latchedTopicForwarderOptions({latched}, false);

  EXPECT_EQ(latched_options.inbound_topics.count("/tf_static"), 1U);
  EXPECT_TRUE(latched_options.outbound_topics.empty());
}

TEST(ConfigMappingTest, MapsPerTopicRosTopicStatisticsPatterns) {
  auto enabled = makeTopic("/enabled/.*", bc::Direction::Out);
  enabled.enable_ros_topic_stats = true;
  const auto disabled = makeTopic("/disabled/.*", bc::Direction::Out);
  auto inbound = makeTopic("/inbound/.*", bc::Direction::In);
  inbound.enable_ros_topic_stats = true;

  const auto options = topicForwarderOptions({enabled, disabled, inbound}, false, 1, 10, {}, testLogger());

  EXPECT_TRUE(matchesAnyPattern("/enabled/data", options.ros_topic_stats_topic_patterns));
  EXPECT_FALSE(matchesAnyPattern("/disabled/data", options.ros_topic_stats_topic_patterns));
  EXPECT_FALSE(matchesAnyPattern("/inbound/data", options.ros_topic_stats_topic_patterns));
}

TEST(ConfigMappingTest, GlobalRosTopicStatisticsOverridesPerTopicValues) {
  const auto enabled_by_global = makeTopic("/global/.*", bc::Direction::Out);
  const auto inbound = makeTopic("/inbound/.*", bc::Direction::In);

  const auto options = topicForwarderOptions({enabled_by_global, inbound}, true, 1, 10, {}, testLogger());

  EXPECT_TRUE(matchesAnyPattern("/global/data", options.ros_topic_stats_topic_patterns));
  EXPECT_FALSE(matchesAnyPattern("/inbound/data", options.ros_topic_stats_topic_patterns));
}

TEST(ConfigMappingTest, MapsRosTopicStatisticsForLatchedTopics) {
  auto enabled = makeTopic("/latched_enabled", bc::Direction::Out);
  enabled.latched = true;
  enabled.enable_ros_topic_stats = true;
  auto enabled_by_global = makeTopic("/latched_global", bc::Direction::Out);
  enabled_by_global.latched = true;

  const auto per_topic_options = latchedTopicForwarderOptions({enabled, enabled_by_global}, false);
  EXPECT_EQ(per_topic_options.ros_topic_stats_topics.count("/latched_enabled"), 1U);
  EXPECT_EQ(per_topic_options.ros_topic_stats_topics.count("/latched_global"), 0U);

  const auto global_options = latchedTopicForwarderOptions({enabled, enabled_by_global}, true);
  EXPECT_EQ(global_options.ros_topic_stats_topics.count("/latched_enabled"), 1U);
  EXPECT_EQ(global_options.ros_topic_stats_topics.count("/latched_global"), 1U);
}

TEST(ConfigMappingTest, OutgoingServiceRoutesKeepsOnlyOutDirection) {
  std::vector<bc::ServiceConfig> services;

  bc::ServiceConfig out_service;
  out_service.service = "/set_bool";
  out_service.direction = bc::Direction::Out;
  out_service.participant = "robot-b";
  out_service.msg_type = "std_srvs/srv/SetBool";
  services.push_back(out_service);

  bc::ServiceConfig in_service;
  in_service.service = "/get_state";
  in_service.direction = bc::Direction::In;
  in_service.participant = "robot-c";
  in_service.msg_type = "std_srvs/srv/Trigger";
  services.push_back(in_service);

  const auto routes = outgoingServiceRoutes(services);

  ASSERT_EQ(routes.size(), 1U);
  EXPECT_EQ(routes.front().service, "/set_bool");
  EXPECT_EQ(routes.front().msg_type, "std_srvs/srv/SetBool");
  EXPECT_EQ(routes.front().participant, "robot-b");
}

} // namespace
} // namespace ros_portal::utils
