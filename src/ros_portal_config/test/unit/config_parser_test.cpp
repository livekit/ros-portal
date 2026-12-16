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

#include "ros_portal_config/config/config_parser.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

namespace ros_portal_config {
namespace {

RosPortalConfig parse(const std::string& yaml) { return ConfigParser{}.parseString(yaml); }

void expectInvalid(const std::string& yaml, const std::string& expected_text) {
  try {
    (void)parse(yaml);
    FAIL() << "Expected ConfigError";
  } catch (const ConfigError& e) {
    EXPECT_NE(std::string(e.what()).find(expected_text), std::string::npos) << e.what();
  }
}

TEST(ConfigParserTest, ParsesMinimalConfig) {
  const auto config = parse(R"(
ros_portal:
  version: "0.0.1"
)");

  EXPECT_EQ(config.version, "0.0.1");
  EXPECT_EQ(config.ros_threads, 0);
  EXPECT_FALSE(config.enable_all_ros_topic_stats);
  EXPECT_TRUE(config.services.empty());
  EXPECT_TRUE(config.topics.empty());
  EXPECT_TRUE(config.video_sources.empty());
}

TEST(ConfigParserTest, IgnoresOptionalSchemaKey) {
  const auto config = parse(R"(
# Copyright 2026 LiveKit
$schema: https://raw.githubusercontent.com/livekit/ros-portal/main/src/ros_portal_config/schema/ros_portal_config.schema.json
ros_portal:
  version: "0.0.1"
)");

  EXPECT_EQ(config.version, "0.0.1");
}

TEST(ConfigParserTest, ParsesFullConfig) {
  const auto config = parse(
      R"(
ros_portal:
  version: "0.0.1"
  ros_threads: 4
  enable_all_ros_topic_stats: true
  services:
    - service: "/go_to_pose"
      direction: "out"
      participant: "robot-a"
      msg_type: "nav2_msgs/srv/ComputePathToPose"
    - service: "/provide_status"
      direction: "out"
      participant: "robot-a"
      msg_type: "std_srvs/srv/Trigger"
  topics:
    - topic: "/camera/image_raw"
      direction: "out"
      max_rate_hz: 15
      enable_ros_topic_stats: true
    - topic: "/odom"
      direction: "bidirectional"
      encoding: "jsonschema"
    - topic: "/teleop_cmd"
      direction: "in"
      preserve_id: true
  video_sources:
    - track_name: "front_camera"
      source:
        type: "gstreamer"
        pipeline: "videotestsrc ! x264enc name=lk_encoder ! appsink name=lk_appsink"
        codec: "h264"
        resolution:
          width: 1920
          height: 1080
        rate_control:
          element: "lk_encoder"
          property: "bitrate"
          unit: "kbps"
      publish_options:
        max_bitrate_bps: 3500000
        max_framerate: 30
    - track_name: "pattern_camera"
      simulcast: true
      source:
        type: "pattern"
)");

  EXPECT_EQ(config.ros_threads, 4);
  EXPECT_TRUE(config.enable_all_ros_topic_stats);

  ASSERT_EQ(config.services.size(), 2u);
  EXPECT_EQ(config.services[0].service, "/go_to_pose");
  EXPECT_EQ(config.services[0].direction, Direction::Out);
  EXPECT_EQ(config.services[0].participant, "robot-a");
  EXPECT_EQ(config.services[0].msg_type, "nav2_msgs/srv/ComputePathToPose");
  EXPECT_EQ(config.services[1].direction, Direction::Out);
  EXPECT_EQ(config.services[1].msg_type, "std_srvs/srv/Trigger");

  ASSERT_EQ(config.topics.size(), 3u);
  EXPECT_EQ(config.topics[0].topic, "/camera/image_raw");
  EXPECT_EQ(config.topics[0].direction, Direction::Out);
  EXPECT_FALSE(config.topics[0].preserve_id);
  ASSERT_TRUE(config.topics[0].max_rate_hz.has_value());
  EXPECT_DOUBLE_EQ(*config.topics[0].max_rate_hz, 15.0);
  EXPECT_TRUE(config.topics[0].enable_ros_topic_stats);
  EXPECT_EQ(config.topics[0].encoding, Encoding::Ros2msg); // default
  EXPECT_EQ(config.topics[1].direction, Direction::Bidirectional);
  EXPECT_FALSE(config.topics[1].preserve_id);
  EXPECT_FALSE(config.topics[1].max_rate_hz.has_value());
  EXPECT_EQ(config.topics[1].encoding, Encoding::Jsonschema);
  EXPECT_FALSE(config.topics[1].enable_ros_topic_stats);
  EXPECT_EQ(config.topics[2].direction, Direction::In);
  EXPECT_TRUE(config.topics[2].preserve_id);
  EXPECT_EQ(config.topics[2].encoding, Encoding::Ros2msg); // default

  ASSERT_EQ(config.video_sources.size(), 2u);
  EXPECT_EQ(config.video_sources[0].track_name, "front_camera");
  EXPECT_FALSE(config.video_sources[0].simulcast); // default
  EXPECT_EQ(config.video_sources[0].source.type, CaptureSourceType::Gstreamer);
  ASSERT_TRUE(config.video_sources[0].source.pipeline.has_value());
  EXPECT_EQ(*config.video_sources[0].source.pipeline,
            "videotestsrc ! x264enc name=lk_encoder ! appsink name=lk_appsink");
  ASSERT_TRUE(config.video_sources[0].source.codec.has_value());
  EXPECT_EQ(*config.video_sources[0].source.codec, VideoCodec::H264);
  ASSERT_TRUE(config.video_sources[0].source.resolution.has_value());
  EXPECT_EQ(config.video_sources[0].source.resolution->width, 1920);
  EXPECT_EQ(config.video_sources[0].source.resolution->height, 1080);
  ASSERT_TRUE(config.video_sources[0].source.rate_control.has_value());
  EXPECT_EQ(config.video_sources[0].source.rate_control->element, "lk_encoder");
  EXPECT_EQ(config.video_sources[0].source.rate_control->property, "bitrate");
  EXPECT_EQ(config.video_sources[0].source.rate_control->unit, GstreamerBitrateUnit::Kbps);
  ASSERT_TRUE(config.video_sources[0].publish_options.has_value());
  ASSERT_TRUE(config.video_sources[0].publish_options->max_bitrate_bps.has_value());
  EXPECT_EQ(*config.video_sources[0].publish_options->max_bitrate_bps, 3500000);
  ASSERT_TRUE(config.video_sources[0].publish_options->max_framerate.has_value());
  EXPECT_EQ(*config.video_sources[0].publish_options->max_framerate, 30);
  EXPECT_EQ(config.video_sources[1].track_name, "pattern_camera");
  EXPECT_TRUE(config.video_sources[1].simulcast);
  EXPECT_EQ(config.video_sources[1].source.type, CaptureSourceType::Pattern);
  EXPECT_FALSE(config.video_sources[1].source.pipeline.has_value());
  EXPECT_FALSE(config.video_sources[1].source.pattern.has_value());
}

TEST(ConfigParserTest, ParsesPatternSourceCharacteristics) {
  const auto config = parse(R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "pattern_camera"
      source:
        type: "pattern"
        pattern:
          resolution:
            width: 1280
            height: 720
          framerate_fps: 15
)");

  ASSERT_TRUE(config.video_sources[0].source.pattern.has_value());
  const auto& pattern = *config.video_sources[0].source.pattern;
  ASSERT_TRUE(pattern.resolution.has_value());
  EXPECT_EQ(pattern.resolution->width, 1280);
  EXPECT_EQ(pattern.resolution->height, 720);
  ASSERT_TRUE(pattern.framerate_fps.has_value());
  EXPECT_EQ(*pattern.framerate_fps, 15);
}

TEST(ConfigParserTest, ParsesClockSourceCharacteristics) {
  const auto config = parse(R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "clock"
      source:
        type: "clock"
        clock:
          resolution: { width: 1280, height: 720 }
          framerate_fps: 15
    - track_name: "default_clock"
      source:
        type: "clock"
)");

  ASSERT_EQ(config.video_sources.size(), 2u);
  EXPECT_EQ(config.video_sources[0].source.type, CaptureSourceType::Clock);
  ASSERT_TRUE(config.video_sources[0].source.clock.has_value());
  const auto& clock = *config.video_sources[0].source.clock;
  ASSERT_TRUE(clock.resolution.has_value());
  EXPECT_EQ(clock.resolution->width, 1280);
  EXPECT_EQ(clock.resolution->height, 720);
  ASSERT_TRUE(clock.framerate_fps.has_value());
  EXPECT_EQ(*clock.framerate_fps, 15);
  EXPECT_EQ(config.video_sources[1].source.type, CaptureSourceType::Clock);
  EXPECT_FALSE(config.video_sources[1].source.clock.has_value());
}

TEST(ConfigParserTest, RejectsInvalidClockCharacteristics) {
  for (const auto* fields :
       {"framerate_fps: 0", "resolution: { width: 0, height: 480 }", "resolution: { width: 640, height: -1 }"}) {
    expectInvalid(std::string(R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "clock"
      source:
        type: "clock"
        clock:
          )") + fields,
                  "expected positive integer");
  }
}

TEST(ConfigParserTest, RejectsRemovedSourceBlocks) {
  for (const auto* field : {"device: { index: 0 }", "device: { id: /dev/video0 }", "demo: {}"}) {
    expectInvalid(std::string(R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "camera"
      source:
        type: "gstreamer"
        pipeline: "v4l2src ! vp8enc"
        )") + field,
                  "unknown field");
  }
}

TEST(ConfigParserTest, RejectsNonBooleanSimulcast) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "camera"
      simulcast: "yes please"
      source:
        type: "pattern"
)",
      "boolean");
}

TEST(ConfigParserTest, ParsesRos2IdlEncoding) {
  const auto config = parse(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: "/state"
      direction: "out"
      encoding: "ros2idl"
)");

  ASSERT_EQ(config.topics.size(), 1u);
  EXPECT_EQ(config.topics[0].encoding, Encoding::Ros2idl);
}

TEST(ConfigParserTest, RejectsInvalidTopicEncoding) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: "/state"
      direction: "out"
      encoding: "protobuf"
)",
      "expected 'ros2msg', 'ros2idl', or 'jsonschema'");
}

TEST(ConfigParserTest, RejectsNonNumericMaxRateHz) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: "/tf"
      direction: "out"
      max_rate_hz: "fast"
)",
      "expected number");
}

TEST(ConfigParserTest, RejectsUnknownRootField) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
extra: true
)",
      "unknown field 'extra'");
}

TEST(ConfigParserTest, RejectsMisspelledParticipantField) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: "/provide_status"
      direction: "out"
      msg_type: "std_srvs/srv/Trigger"
      particpant: "robot-a"
)",
      "unknown field 'particpant'");
}

TEST(ConfigParserTest, RejectsUnsupportedVersion) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.2"
)",
      "expected '0.0.1'");
}

TEST(ConfigParserTest, RejectsWrongScalarType) {
  expectInvalid(
      R"(
ros_portal:
  version:
    major: 0
)",
      "expected string");
}

TEST(ConfigParserTest, RejectsWrongSequenceType) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    topic: "/odom"
    direction: "out"
)",
      "expected sequence");
}

TEST(ConfigParserTest, RejectsWrongMapType) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "front_camera"
      source:
        - type
)",
      "expected map");
}

TEST(ConfigParserTest, RejectsInvalidServiceDirection) {
  // Services only support "out"; "in" and "bidirectional" are not accepted.
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: "/go_to_pose"
      direction: "in"
      participant: "robot-a"
      msg_type: "nav2_msgs/srv/ComputePathToPose"
)",
      "expected 'out'");
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: "/go_to_pose"
      direction: "bidirectional"
      participant: "robot-a"
      msg_type: "nav2_msgs/srv/ComputePathToPose"
)",
      "expected 'out'");
}

TEST(ConfigParserTest, RejectsInvalidTopicDirection) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: "/teleop_cmd"
      direction: "sideways"
)",
      "expected 'in', 'out', or 'bidirectional'");
}

TEST(ConfigParserTest, RejectsMissingServiceParticipant) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: "/go_to_pose"
      direction: "out"
      msg_type: "nav2_msgs/srv/ComputePathToPose"
)",
      "missing required field");
}

TEST(ConfigParserTest, RejectsMissingServiceMsgType) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: "/go_to_pose"
      direction: "out"
      participant: "robot-a"
)",
      "missing required field");
}

TEST(ConfigParserTest, RejectsEmptyServiceMsgType) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: "/go_to_pose"
      direction: "out"
      participant: "robot-a"
      msg_type: ""
)",
      "expected nonempty string");
}

TEST(ConfigParserTest, RejectsMissingTopicName) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - direction: "out"
)",
      "missing required field");
}

TEST(ConfigParserTest, RejectsEmptyTopicName) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: ""
      direction: "out"
)",
      "expected nonempty string");
}

TEST(ConfigParserTest, RejectsRemovedTopicVideoOptions) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: "/camera/image_raw"
      direction: "out"
      video_options:
        bitrate_kbps: 3500
)",
      "unknown field 'video_options'");
}

TEST(ConfigParserTest, RejectsRemovedDeviceSourceType) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "usb_camera"
      source:
        type: "device"
)",
      "expected 'gstreamer', 'pattern', or 'clock'");
}

TEST(ConfigParserTest, RejectsInvalidVideoSourceCodec) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "front_camera"
      source:
        type: "gstreamer"
        pipeline: "videotestsrc ! x264enc"
        codec: "mpeg2"
)",
      "expected 'h264', 'h265', 'vp8', 'vp9', or 'av1'");
}

TEST(ConfigParserTest, RejectsInvalidVideoSourcePublishBitrate) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  video_sources:
    - track_name: "front_camera"
      source:
        type: "gstreamer"
        pipeline: "videotestsrc ! x264enc"
      publish_options:
        max_bitrate_bps: 0
)",
      "expected positive integer");
}

TEST(ConfigParserTest, RejectsAudioOptions) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: "/mic/audio_left"
      direction: "out"
      audio_options:
        bitrate_kbps: 500
)",
      "unknown field 'audio_options'");
}

TEST(ConfigParserTest, ParsesFile) {
  const auto path = std::filesystem::path(ROS_PORTAL_CONFIG_TEST_DIR) / "config" / "test_config.yaml";

  const auto config = ConfigParser{}.parseFile(path);

  EXPECT_EQ(config.version, "0.0.1");
  EXPECT_EQ(config.ros_threads, 4);
  EXPECT_FALSE(config.enable_all_ros_topic_stats);
  ASSERT_EQ(config.services.size(), 2u);
  ASSERT_EQ(config.topics.size(), 6u);
  ASSERT_EQ(config.video_sources.size(), 2u);
  EXPECT_EQ(config.topics[0].topic, "/camera/image_raw");
  EXPECT_FALSE(config.topics[0].preserve_id);
  EXPECT_FALSE(config.topics[0].max_rate_hz.has_value());
  EXPECT_EQ(config.topics[1].topic, "/lidar/points");
  ASSERT_TRUE(config.topics[1].max_rate_hz.has_value());
  EXPECT_DOUBLE_EQ(*config.topics[1].max_rate_hz, 10.0);
  EXPECT_TRUE(config.topics[1].enable_ros_topic_stats);
  EXPECT_EQ(config.topics[5].topic, "/teleop_cmd");
  EXPECT_TRUE(config.topics[5].preserve_id);
  EXPECT_EQ(config.video_sources[0].track_name, "front_camera");
  EXPECT_FALSE(config.video_sources[0].simulcast);
  EXPECT_TRUE(config.video_sources[1].simulcast);
  EXPECT_EQ(config.video_sources[1].source.type, CaptureSourceType::Pattern);
  ASSERT_TRUE(config.video_sources[1].source.pattern.has_value());
  EXPECT_EQ(config.video_sources[1].source.pattern->resolution->width, 640);
}

TEST(ConfigParserTest, ParsesEmptySequences) {
  const auto config = parse(
      R"(
ros_portal:
  version: "0.0.1"
  services: []
  topics: []
)");

  EXPECT_TRUE(config.services.empty());
  EXPECT_TRUE(config.topics.empty());
}

TEST(ConfigParserTest, ConfigErrorExposesStructuredFields) {
  try {
    (void)parse(R"(
ros_portal:
  version: "0.0.2"
)");
    FAIL() << "Expected ConfigError";
  } catch (const ConfigError& e) {
    EXPECT_EQ(e.context(), "$.ros_portal.version at line 3, column 12");
    EXPECT_EQ(e.expected(), "'0.0.1'");
    EXPECT_EQ(e.detail(), "found '0.0.2'");
  }
}

TEST(ConfigParserTest, ErrorContextIncludesLineAndColumn) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: "/teleop_cmd"
      direction: "sideways"
)",
      "at line 6, column 18");
}

TEST(ConfigParserTest, MissingFieldErrorHasNoLineColumn) {
  try {
    (void)parse(
        R"(
ros_portal:
  version: "0.0.1"
  topics:
    - direction: "out"
)");
    FAIL() << "Expected ConfigError";
  } catch (const ConfigError& e) {
    EXPECT_EQ(e.context(), "$.ros_portal.topics[0].topic");
    EXPECT_EQ(e.detail(), "missing required field");
    EXPECT_EQ(std::string(e.what()).find("at line"), std::string::npos) << e.what();
  }
}

TEST(ConfigParserTest, RejectsMalformedYamlString) {
  try {
    (void)parse("ros_portal: \"unterminated");
    FAIL() << "Expected ConfigError";
  } catch (const ConfigError& e) {
    EXPECT_EQ(e.context(), "<string>");
    EXPECT_EQ(e.expected(), "valid YAML config");
  }
}

TEST(ConfigParserTest, RejectsEmptyDocument) { expectInvalid("", "expected map"); }

TEST(ConfigParserTest, RejectsNonMapRoot) { expectInvalid("- just a sequence", "expected map"); }

TEST(ConfigParserTest, RejectsMissingRosPortalKey) {
  expectInvalid(
      R"(
unrelated: true
)",
      "unknown field 'unrelated'");
}

TEST(ConfigParserTest, RejectsMissingVersion) {
  expectInvalid(
      R"(
ros_portal: {}
)",
      "missing required field");
}

TEST(ConfigParserTest, RejectsUnknownRoomNameField) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  room_name: "robo_room"
)",
      "unknown field 'room_name'");
}

TEST(ConfigParserTest, RejectsRoomOptionsField) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  room_options:
    join_retries: 3
)",
      "unknown field 'room_options'");
}

TEST(ConfigParserTest, RejectsMissingServiceDirection) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: "/go_to_pose"
      participant: "robot-a"
)",
      "missing required field");
}

TEST(ConfigParserTest, RejectsMissingTopicDirection) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topics:
    - topic: "/odom"
)",
      "missing required field");
}

TEST(ConfigParserTest, RejectsEmptyServiceName) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: ""
      direction: "out"
      participant: "robot-a"
)",
      "expected nonempty string");
}

TEST(ConfigParserTest, RejectsEmptyParticipant) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  services:
    - service: "/go_to_pose"
      direction: "out"
      participant: ""
)",
      "expected nonempty string");
}

TEST(ConfigParserTest, RejectsRemovedTopicPollingPeriodField) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  topic_polling_period_ms: 500
)",
      "unknown field 'topic_polling_period_ms'");
}

TEST(ConfigParserTest, RejectsInvalidRosThreads) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  ros_threads: -1
)",
      "expected integer >= 0");
}

TEST(ConfigParserTest, RejectsNonScalarMapKey) {
  expectInvalid(
      R"(
ros_portal:
  version: "0.0.1"
  ? [complex, key]
  : true
)",
      "expected string key");
}

TEST(ConfigParserTest, ParsesFromMissingFileThrowsConfigError) {
  const auto path = std::filesystem::path(ROS_PORTAL_CONFIG_TEST_DIR) / "config" / "does_not_exist.yaml";

  try {
    (void)ConfigParser{}.parseFile(path);
    FAIL() << "Expected ConfigError";
  } catch (const ConfigError& e) {
    EXPECT_EQ(e.context(), path.string());
    EXPECT_EQ(e.expected(), "valid YAML config");
  }
}

TEST(ConfigParserTest, ParsesMalformedFileThrowsConfigError) {
  const auto unique = std::filesystem::file_time_type::clock::now().time_since_epoch().count();
  const auto path =
      std::filesystem::temp_directory_path() / ("ros_portal_malformed_config_" + std::to_string(unique) + ".yaml");
  std::ofstream out(path);
  out << "ros_portal: \"unterminated";
  out.close();

  try {
    (void)ConfigParser{}.parseFile(path);
    FAIL() << "Expected ConfigError";
  } catch (const ConfigError& e) {
    EXPECT_EQ(e.context(), path.string());
    EXPECT_EQ(e.expected(), "valid YAML config");
  }
  std::remove(path.string().c_str());
}

TEST(ConfigParserTest, ParsesAgents) {
  const auto config = parse(R"(
ros_portal:
  version: "0.0.1"
  agents:
    - name: hey-ros
      dispatch_url: https://example.livekit.cloud/agents/hey-ros/_/dispatch
      wakeword_topic: /wakeword/detected
      ros_audio_topic: /audio/microphone
      agent_audio_track: /agent/speech
    - name: teleop
      dispatch_url: https://example.livekit.cloud/agents/teleop/_/dispatch
      wakeword_topic: /wakeword_teleop/detected
  topics:
    - topic: /audio/microphone
      direction: in
)");
  ASSERT_EQ(config.agents.size(), 2U);
  EXPECT_EQ(config.agents[0].name, "hey-ros");
  EXPECT_EQ(config.agents[0].dispatch_url, "https://example.livekit.cloud/agents/hey-ros/_/dispatch");
  EXPECT_EQ(config.agents[0].wakeword_topic, "/wakeword/detected");
  EXPECT_EQ(config.agents[0].ros_audio_topic, "/audio/microphone");
  EXPECT_EQ(config.agents[0].agent_audio_track, "/agent/speech");
  EXPECT_FALSE(config.agents[1].ros_audio_topic.has_value());
  EXPECT_FALSE(config.agents[1].agent_audio_track.has_value());
}

TEST(ConfigParserTest, RejectsInvalidAgents) {
  const std::string root = "ros_portal:\n  version: '0.0.1'\n  agents:\n";
  const std::string agent =
      "    - name: a\n      dispatch_url: https://example.com/dispatch\n"
      "      wakeword_topic: /wakeword/detected\n";
  expectInvalid(root + agent + agent, "unique agent names");
  expectInvalid(root + "    - name: a\n      wakeword_topic: /wakeword/detected\n", "missing required field");
  const std::string gated = root + agent + "      ros_audio_topic: /mic\n  topics:\n    - topic: /mic\n";
  expectInvalid(gated + "      direction: out\n", "ros_audio_topic absent from outbound topics");
  expectInvalid(gated + "      direction: bidirectional\n", "ros_audio_topic absent from outbound topics");
  expectInvalid(root +
                    "    - name: a\n      dispatch_url: https://example.com/dispatch\n"
                    "      wakeword_topic: /w\n      wakeword: true\n",
                "unknown field 'wakeword'");
}

TEST(ConfigParserTest, ConvertsDirectionToString) {
  EXPECT_STREQ(toString(Direction::In), "in");
  EXPECT_STREQ(toString(Direction::Out), "out");
  EXPECT_STREQ(toString(Direction::Bidirectional), "bidirectional");
}

} // namespace
} // namespace ros_portal_config
