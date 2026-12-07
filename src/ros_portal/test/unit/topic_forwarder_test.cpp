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

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_status_wrapper.hpp>
#include <audio_common_msgs/msg/audio_data.hpp>
#include <audio_common_msgs/msg/audio_info.hpp>
#include <foxglove_msgs/msg/raw_audio.hpp>
#include <functional>
#include <memory>
#include <optional>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "diagnostics_test_utils.hpp"
#include "ros_portal/diagnostics/diagnostics_fns.hpp"
#include "ros_portal/schema/manager.hpp"
#include "ros_portal/utils/jpeg_encoder.hpp"
#include "ros_portal/utils/ros_utils.hpp"
#include "ros_portal/utils/topic_matcher.hpp"
#include "ros_portal/utils/video_frame_metadata.hpp"

// TopicForwarder now creates its subscriptions and publishers directly on the
// ROS node it is given, so these unit tests cover only the node-independent
// logic (construction validation, incoming-topic matching, and QoS
// negotiation against the live ROS graph). End-to-end forwarding behaviour
// (data push, image capture, inbound republishing) is exercised by the
// integration tests.
namespace ros_portal {
namespace {

std::optional<std::string> valueFor(const diagnostic_updater::DiagnosticStatusWrapper& status, const std::string& key) {
  for (const auto& value : status.values) {
    if (value.key == key) {
      return value.value;
    }
  }
  return std::nullopt;
}

TopicForwarder::Options makeOptions() {
  TopicForwarder::Options options;
  options.outgoing_topic_patterns = utils::compileRegexPatterns(std::vector<std::string>{"/allowed/.*"});
  options.incoming_topic_patterns = utils::compileRegexPatterns(std::vector<std::string>{"/remote/.*"});
  options.best_effort_qos_topic_patterns = utils::compileRegexPatterns(std::vector<std::string>{"/best_effort"});
  options.min_qos_depth = 2;
  options.max_qos_depth = 4;
  return options;
}

// Minimal LiveKit callbacks that only need to be present for the forwarder to
// construct; these tests never publish to a LiveKit track.
TopicForwarder::LiveKitMethods makeLiveKitMethods() {
  TopicForwarder::LiveKitMethods livekit_methods;
  livekit_methods.is_room_available = []() { return true; };
  livekit_methods.publish_data_track = [](const std::string&, const livekit::DataTrackSchemaId&)
      -> livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string> {
    return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::failure("unused");
  };
  livekit_methods.publish_video_track =
      [](const std::string&, int,
         int) -> livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string> {
    return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::failure("unused");
  };
  livekit_methods.schema.define_schema = [](const livekit::DataTrackSchemaId&, const std::string&) { return true; };
  livekit_methods.schema.get_schema = [](const livekit::DataTrackSchemaId&, const std::string&) {
    return std::nullopt;
  };
  return livekit_methods;
}

} // namespace

using namespace std::chrono_literals;

class TopicForwarderTest : public ::testing::Test {
protected:
  TopicForwarder::NodeInterfaces nodeInterfaces() {
    return {node_->get_node_base_interface(),    node_->get_node_clock_interface(),
            node_->get_node_logging_interface(), node_->get_node_parameters_interface(),
            node_->get_node_timers_interface(),  node_->get_node_topics_interface(),
            node_->get_node_graph_interface()};
  }

  void SetUp() override {
    node_ = std::make_shared<rclcpp::Node>("topic_forwarder_unit_test");
    diagnostics_updater_ = std::make_shared<diagnostic_updater::Updater>(node_);
    diagnostics_updater_->setHardwareID("ros_portal");
    diagnostics_fns_ = test::makeDiagnosticsFns(diagnostics_updater_);
  }

  void TearDown() override {
    diagnostics_fns_ = {};
    diagnostics_updater_.reset();
    node_.reset();
  }

  TopicForwarder makeForwarder() {
    return TopicForwarder(makeOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);
  }

  // Spins the node until the ROS graph reflects a predicate (e.g. a freshly
  // created publisher has been discovered) or the timeout elapses.
  bool spinUntil(const std::function<bool()>& predicate, std::chrono::milliseconds timeout = 2s) {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    executor.spin_some();
    return predicate();
  }

  bool waitForPublishers(const std::string& topic, size_t expected) {
    return spinUntil([&]() { return node_->get_publishers_info_by_topic(topic).size() == expected; });
  }

  // Mirrors production discovery, where RosPortal hands each forwarder a graph
  // snapshot it queried once for all of them.
  void reconcileFromGraph(TopicForwarder& forwarder) { forwarder.reconcileTopics(node_->get_topic_names_and_types()); }

  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<diagnostic_updater::Updater> diagnostics_updater_;
  diagnostics::DiagnosticsManagerFns diagnostics_fns_;
};

TEST_F(TopicForwarderTest, WorksWithoutSharedNodeOwnership) {
  auto node = std::make_unique<rclcpp::Node>("interfaces_only_topic_forwarder");
  EXPECT_TRUE(node->weak_from_this().expired());
  TopicForwarder::NodeInterfaces interfaces{node->get_node_base_interface(),    node->get_node_clock_interface(),
                                            node->get_node_logging_interface(), node->get_node_parameters_interface(),
                                            node->get_node_timers_interface(),  node->get_node_topics_interface(),
                                            node->get_node_graph_interface()};
  TopicForwarder forwarder(makeOptions(), std::move(interfaces), makeLiveKitMethods(), diagnostics_fns_);
  forwarder.reconcileTopics({{"/allowed/interfaces", {"std_msgs/msg/String"}}});
  EXPECT_EQ(node->count_subscribers("/allowed/interfaces"), 1U);
}

TEST_F(TopicForwarderTest, ConstructorRejectsMissingInterfaces) {
  EXPECT_THROW(TopicForwarder(makeOptions(), TopicForwarder::NodeInterfaces{}, makeLiveKitMethods(), diagnostics_fns_),
               std::invalid_argument);
}

TEST_F(TopicForwarderTest, ConstructorRejectsMissingLiveKitMethods) {
  EXPECT_THROW(TopicForwarder(makeOptions(), nodeInterfaces(), TopicForwarder::LiveKitMethods{}, diagnostics_fns_),
               std::invalid_argument);
}

TEST_F(TopicForwarderTest, ConstructorRejectsMissingDiagnostics) {
  EXPECT_THROW(TopicForwarder(makeOptions(), nodeInterfaces(), makeLiveKitMethods(), {}), std::invalid_argument);
}

TEST_F(TopicForwarderTest, IncomingTopicAllowedUsesConfiguredPatterns) {
  auto forwarder = makeForwarder();

  EXPECT_TRUE(forwarder.isIncomingTopicAllowed("/remote/cmd"));
  EXPECT_FALSE(forwarder.isIncomingTopicAllowed("/blocked/cmd"));
}

TEST_F(TopicForwarderTest, TypeResolutionWorksBeforeAndAfterLocalEndpointAppears) {
  const auto forwarder = makeForwarder();
  const livekit::DataTrackSchemaId string_schema{"std_msgs/msg/String", livekit::DataTrackSchemaEncoding::Ros2Msg};

  // A track may arrive before any application node advertises its ROS topic.
  // Its schema name is a candidate type, but SchemaManager still has to render
  // and compare the exact local definition before a publisher is made.
  EXPECT_EQ(forwarder.resolveInboundRosTopicType("/remote/late", string_schema), "std_msgs/msg/String");

  auto subscription = node_->create_subscription<std_msgs::msg::String>(
      "/remote/late", 10, [](const std_msgs::msg::String::ConstSharedPtr&) {});
  ASSERT_NE(subscription, nullptr);
  ASSERT_TRUE(spinUntil([&]() {
    const auto topics = node_->get_topic_names_and_types();
    return topics.count("/remote/late") > 0U;
  }));

  // Once an endpoint exists, the graph agrees with the schema regardless of
  // arrival order. Conflicting remote metadata cannot override that graph type.
  EXPECT_EQ(forwarder.resolveInboundRosTopicType("/remote/late", string_schema), "std_msgs/msg/String");
  const livekit::DataTrackSchemaId conflicting_schema{"geometry_msgs/msg/Pose",
                                                      livekit::DataTrackSchemaEncoding::Ros2Msg};
  EXPECT_EQ(forwarder.resolveInboundRosTopicType("/remote/late", conflicting_schema), "std_msgs/msg/String");
}

TEST_F(TopicForwarderTest, TypeResolutionFallsBackWhenSnapshotProviderReturnsNull) {
  auto options = makeOptions();
  options.topic_snapshot = []() { return TopicGraphSnapshot{}; };
  const TopicForwarder forwarder(std::move(options), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  auto subscription = node_->create_subscription<std_msgs::msg::String>(
      "/remote/null_snapshot", 10, [](const std_msgs::msg::String::ConstSharedPtr&) {});
  ASSERT_NE(subscription, nullptr);
  ASSERT_TRUE(spinUntil([&]() { return node_->get_topic_names_and_types().count("/remote/null_snapshot") > 0U; }));

  EXPECT_EQ(forwarder.resolveInboundRosTopicType("/remote/null_snapshot", std::nullopt), "std_msgs/msg/String");
}

TEST_F(TopicForwarderTest, FoxgloveAudioOnOutboundPatternUsesNativeAudioTrack) {
  constexpr char topic[] = "/allowed/mic";
  std::atomic<int> published_rate{0};
  auto methods = makeLiveKitMethods();
  methods.publish_audio_track = [&published_rate](const std::string& name, int rate, int) {
    if (name == "/allowed/mic") {
      published_rate.store(rate);
    }
    return TopicForwarder::AudioTrackSink{};
  };
  TopicForwarder forwarder(makeOptions(), nodeInterfaces(), std::move(methods), diagnostics_fns_);

  auto source = std::make_shared<rclcpp::Node>("external_pcm_source");
  auto publisher = source->create_publisher<foxglove_msgs::msg::RawAudio>(topic, 10);
  ASSERT_TRUE(waitForPublishers(topic, 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() == 1U; }));

  foxglove_msgs::msg::RawAudio frame;
  frame.format = "pcm-s16";
  frame.sample_rate = 48000U;
  frame.number_of_channels = 1U;
  frame.data.assign(960U, 0U);
  EXPECT_TRUE(spinUntil([&]() {
    publisher->publish(frame);
    return published_rate.load() == 48000;
  }));
}

TEST_F(TopicForwarderTest, AudioCommonDataUsesItsSiblingAudioInfo) {
  constexpr char topic[] = "/allowed/mic/audio";
  std::atomic<int> published_rate{0};
  auto methods = makeLiveKitMethods();
  methods.publish_audio_track = [&published_rate](const std::string& name, int rate, int) {
    if (name == "/allowed/mic/audio") {
      published_rate.store(rate);
    }
    return TopicForwarder::AudioTrackSink{};
  };
  TopicForwarder forwarder(makeOptions(), nodeInterfaces(), std::move(methods), diagnostics_fns_);

  // audio_capture latches its AudioInfo and repeats it every 5 s.
  auto source = std::make_shared<rclcpp::Node>("external_audio_capture");
  auto info_publisher = source->create_publisher<audio_common_msgs::msg::AudioInfo>(
      "/allowed/mic/audio_info", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
  audio_common_msgs::msg::AudioInfo info;
  info.channels = 1U;
  info.sample_rate = 44100U;
  info.sample_format = "S16LE";
  info.coding_format = "wave";
  info_publisher->publish(info);
  auto publisher = source->create_publisher<audio_common_msgs::msg::AudioData>(topic, 10);
  ASSERT_TRUE(waitForPublishers(topic, 1U));
  ASSERT_TRUE(waitForPublishers("/allowed/mic/audio_info", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() == 1U; }));

  audio_common_msgs::msg::AudioData chunk;
  chunk.data.assign(882U, 0U);
  EXPECT_TRUE(spinUntil([&]() {
    publisher->publish(chunk);
    return published_rate.load() == 44100;
  }));
}

TEST_F(TopicForwarderTest, AudioReapsAndRestoresWhenOnlyItsLocalOutputRemains) {
  constexpr char topic[] = "/allowed/mic";
  using Message = foxglove_msgs::msg::RawAudio;
  auto options = makeOptions();
  options.inactive_subscription_grace = 0ms;
  auto methods = makeLiveKitMethods();
  methods.publish_audio_track = [](const std::string&, int, int) { return TopicForwarder::AudioTrackSink{}; };
  TopicForwarder forwarder(std::move(options), nodeInterfaces(), std::move(methods), diagnostics_fns_);

  // The topic name and type remain visible through the bridge's own output.
  auto bridge_output = node_->create_publisher<Message>(topic, 10);
  auto source = std::make_shared<rclcpp::Node>("external_pcm_source");
  auto publisher = source->create_publisher<Message>(topic, 10);
  ASSERT_TRUE(waitForPublishers(topic, 2U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() == 1U; }));

  publisher.reset();
  ASSERT_TRUE(waitForPublishers(topic, 1U));
  EXPECT_TRUE(forwarder.reapExpiredSubscriptions());
  EXPECT_EQ(node_->count_subscribers(topic), 0U);

  publisher = source->create_publisher<Message>(topic, 10);
  ASSERT_TRUE(waitForPublishers(topic, 2U));
  EXPECT_FALSE(forwarder.reapExpiredSubscriptions());
  EXPECT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() == 1U; }));
}

TEST_F(TopicForwarderTest, SubscriptionIsRemovedAfterPublisherGracePeriod) {
  auto options = makeOptions();
  options.inactive_subscription_grace = 0ms;
  TopicForwarder forwarder(std::move(options), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/ephemeral", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/ephemeral", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() == 1U; }));

  publisher.reset();
  ASSERT_TRUE(waitForPublishers("/allowed/ephemeral", 0U));
  reconcileFromGraph(forwarder);
  EXPECT_TRUE(forwarder.reapExpiredSubscriptions());
  ASSERT_TRUE(spinUntil([&]() { return node_->count_subscribers("/allowed/ephemeral") == 0U; }));
}

TEST_F(TopicForwarderTest, SubscriptionIsReestablishedWhenPublisherReturnsAfterGracePeriod) {
  auto options = makeOptions();
  options.inactive_subscription_grace = 40ms;
  TopicForwarder forwarder(std::move(options), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/returning", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/returning", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() == 1U; }));

  publisher.reset();
  ASSERT_TRUE(waitForPublishers("/allowed/returning", 0U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return forwarder.reapExpiredSubscriptions(); }, 500ms));
  ASSERT_TRUE(spinUntil([&]() { return node_->count_subscribers("/allowed/returning") == 0U; }));

  publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/returning", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/returning", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() == 1U; }));
}

TEST_F(TopicForwarderTest, ExpiryDeadlineIsOnlyReportedWhilePublishersAreAbsent) {
  auto options = makeOptions();
  options.inactive_subscription_grace = 10s;
  TopicForwarder forwarder(std::move(options), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  // Nothing subscribed yet, so the discovery worker is owed no timed wake-up.
  EXPECT_FALSE(forwarder.nextExpiryDeadline().has_value());

  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/ephemeral", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/ephemeral", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() == 1U; }));

  // A live publisher keeps the subscription off the clock.
  EXPECT_FALSE(forwarder.nextExpiryDeadline().has_value());

  publisher.reset();
  ASSERT_TRUE(waitForPublishers("/allowed/ephemeral", 0U));
  const auto before = std::chrono::steady_clock::now();
  reconcileFromGraph(forwarder);

  // The grace period starts on the reconcile that observed zero publishers, so
  // the worker can sleep until it elapses instead of polling for it.
  const auto deadline = forwarder.nextExpiryDeadline();
  ASSERT_TRUE(deadline.has_value());
  EXPECT_GE(*deadline, before + 10s);
  EXPECT_FALSE(forwarder.reapExpiredSubscriptions());
}

TEST_F(TopicForwarderTest, DiagnosticsWarnsAfterInboundSchemaValidationFailure) {
  auto subscription = node_->create_subscription<std_msgs::msg::String>(
      "/remote/schema_mismatch", 10, [](const std_msgs::msg::String::ConstSharedPtr&) {});
  ASSERT_NE(subscription, nullptr);
  ASSERT_TRUE(spinUntil([&]() {
    const auto topics = node_->get_topic_names_and_types();
    return topics.count("/remote/schema_mismatch") > 0U;
  }));

  auto forwarder = makeForwarder();
  diagnostic_updater::DiagnosticStatusWrapper ok_status;
  forwarder.populateStatus(ok_status);
  EXPECT_EQ(ok_status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(valueFor(ok_status, "inbound.failures"), "0");
  // Schema outcomes are folded into the inbound/outbound failure counters and are no
  // longer published as their own fields.
  EXPECT_FALSE(valueFor(ok_status, "inbound_schemas_incorrect").has_value());
  EXPECT_FALSE(valueFor(ok_status, "schema.definitions_active").has_value());
  EXPECT_FALSE(valueFor(ok_status, "schema.define_failures").has_value());
  EXPECT_FALSE(valueFor(ok_status, "schema.render_failures").has_value());
  EXPECT_FALSE(valueFor(ok_status, "schema.encoding_mismatch_skips").has_value());
  EXPECT_FALSE(valueFor(ok_status, "schema.inbound_rejected_no_encoding").has_value());
  EXPECT_FALSE(valueFor(ok_status, "schema.inbound_rejected_name_mismatch").has_value());
  EXPECT_FALSE(valueFor(ok_status, "schema.inbound_rejected_remote_unavailable").has_value());
  EXPECT_FALSE(valueFor(ok_status, "schema.inbound_rejected_definition_differs").has_value());

  TopicForwarder::RemoteDataTrackDescriptor descriptor;
  descriptor.sid = "schema-mismatch-sid";
  descriptor.track_name = "/remote/schema_mismatch";
  descriptor.publisher_identity = "remote_robot";
  descriptor.schema = livekit::DataTrackSchemaId{"geometry_msgs/msg/Pose", livekit::DataTrackSchemaEncoding::Ros2Msg};
  descriptor.frame_encoding = livekit::DataTrackFrameEncoding::Cdr;

  forwarder.onDataTrackPublished(std::move(descriptor));

  diagnostic_updater::DiagnosticStatusWrapper warn_status;
  forwarder.populateStatus(warn_status);
  EXPECT_EQ(warn_status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  // The rejected track's schema name mismatch is counted as an inbound failure.
  EXPECT_EQ(valueFor(warn_status, "inbound.failures"), "1");
}

// Case: A remote track claims a bidirectional topic before its local publisher appears.
// 1. Create the inbound LiveKit-to-ROS publisher.
// 2. Add a local ROS publisher and discover the outbound subscription.
// 3. Verify the inbound sample is not echoed while the local sample is forwarded.
TEST_F(TopicForwarderTest, InboundTrackDoesNotBlockLocalOutboundForwardingOrEcho) {
  auto options = makeOptions();
  options.incoming_topic_patterns = utils::compileRegexPatterns(std::vector<std::string>{"/allowed/.*"});
  auto push_count = std::make_shared<std::atomic<int>>(0);
  auto livekit_methods = makeLiveKitMethods();
  livekit_methods.publish_data_track = [push_count](const std::string&, const livekit::DataTrackSchemaId&)
      -> livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string> {
    auto writer = std::make_shared<TopicForwarder::DataTrackWriter>();
    writer->try_push = [push_count](const std::uint8_t*, std::size_t) {
      push_count->fetch_add(1);
      return livekit::Result<void, std::string>::success();
    };
    return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::success(std::move(writer));
  };
  TopicForwarder forwarder(std::move(options), nodeInterfaces(), std::move(livekit_methods), diagnostics_fns_);

  const std::string inbound_json = R"({"data":"from LiveKit"})";
  const std::vector<std::uint8_t> inbound_payload(inbound_json.begin(), inbound_json.end());

  auto release_inbound = std::make_shared<std::atomic_bool>(false);
  auto delivered_inbound = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteDataTrackDescriptor descriptor;
  descriptor.sid = "inbound-first-sid";
  descriptor.track_name = "/allowed/data";
  descriptor.publisher_identity = "remote_robot";
  descriptor.schema = livekit::DataTrackSchemaId{"std_msgs/msg/String", livekit::DataTrackSchemaEncoding::JsonSchema};
  descriptor.frame_encoding = livekit::DataTrackFrameEncoding::Json;
  descriptor.subscribe = [release_inbound, delivered_inbound, inbound_payload]() {
    auto stream = std::make_shared<TopicForwarder::RemoteDataTrackStream>();
    stream->read = [release_inbound, delivered_inbound, inbound_payload](livekit::DataTrackFrame& frame) {
      while (!release_inbound->load()) {
        std::this_thread::sleep_for(1ms);
      }
      if (delivered_inbound->exchange(true)) {
        return false;
      }
      frame.payload = inbound_payload;
      return true;
    };
    stream->close = [release_inbound]() { release_inbound->store(true); };
    stream->terminal_error = []() { return std::optional<std::string>{}; };
    return livekit::Result<std::shared_ptr<TopicForwarder::RemoteDataTrackStream>, std::string>::success(
        std::move(stream));
  };
  forwarder.onDataTrackPublished(std::move(descriptor));
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1U));

  // A local publisher appears after the inbound track claimed the same topic.
  // Polling must still create the outbound subscription.
  auto local_publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 2U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return local_publisher->get_subscription_count() > 0U; }));

  // The inbound publication must not be echoed back to LiveKit.
  release_inbound->store(true);
  ASSERT_TRUE(spinUntil([&]() { return delivered_inbound->load(); }));
  spinUntil([]() { return false; }, 100ms);
  EXPECT_EQ(push_count->load(), 0);

  // A publication from the application on that same topic still goes outbound.
  std_msgs::msg::String local_msg;
  local_msg.data = "from local ROS";
  local_publisher->publish(local_msg);
  ASSERT_TRUE(spinUntil([&]() { return push_count->load() == 1; }));
}

TEST_F(TopicForwarderTest, QoSDefaultsToMinDepthBestEffortVolatile) {
  auto forwarder = makeForwarder();

  const auto qos = forwarder.determineQoS("/allowed/data");

  EXPECT_EQ(qos.depth(), 2u);
  EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(qos.durability(), rclcpp::DurabilityPolicy::Volatile);
}

// History depth is not propagated through DDS discovery, so endpoint info
// reports depth 0 and the depth-summing/clamping branch of determineQoS cannot
// be observed here; these tests assert only the reliability/durability
// negotiation, which discovery does report.
TEST_F(TopicForwarderTest, QoSUsesReliableTransientLocalWhenAllPublishersMatch) {
  rclcpp::QoS offered_qos{rclcpp::KeepLast(3)};
  offered_qos.reliable();
  offered_qos.transient_local();
  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", offered_qos);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1u));

  auto forwarder = makeForwarder();
  const auto qos = forwarder.determineQoS("/allowed/data");

  EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(qos.durability(), rclcpp::DurabilityPolicy::TransientLocal);
}

TEST_F(TopicForwarderTest, QoSFallsBackForMixedPolicies) {
  rclcpp::QoS reliable_qos{rclcpp::KeepLast(5)};
  reliable_qos.reliable();
  reliable_qos.transient_local();
  rclcpp::QoS best_effort_qos{rclcpp::KeepLast(5)};
  best_effort_qos.best_effort();
  best_effort_qos.durability_volatile();
  auto reliable_publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", reliable_qos);
  auto best_effort_publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", best_effort_qos);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 2u));

  auto forwarder = makeForwarder();
  const auto qos = forwarder.determineQoS("/allowed/data");

  EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(qos.durability(), rclcpp::DurabilityPolicy::Volatile);
}

TEST_F(TopicForwarderTest, QoSBestEffortOverrideWins) {
  rclcpp::QoS reliable_qos{rclcpp::KeepLast(3)};
  reliable_qos.reliable();
  auto publisher = node_->create_publisher<std_msgs::msg::String>("/best_effort", reliable_qos);
  ASSERT_TRUE(waitForPublishers("/best_effort", 1u));

  auto forwarder = makeForwarder();
  const auto qos = forwarder.determineQoS("/best_effort");

  EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
}

namespace {

// Options with a single outbound data topic and an optional rate cap on it.
TopicForwarder::Options makeRateCapOptions(std::optional<double> max_rate_hz) {
  TopicForwarder::Options options;
  options.outgoing_topic_patterns = utils::compileRegexPatterns(std::vector<std::string>{"/allowed/.*"});
  options.min_qos_depth = 2;
  options.max_qos_depth = 10;
  if (max_rate_hz.has_value()) {
    options.outbound_rate_limits = {{"/allowed/data", *max_rate_hz}};
  }
  return options;
}

// LiveKit callbacks whose data-track writer counts every forwarded payload.
TopicForwarder::LiveKitMethods makeCountingLiveKitMethods(std::shared_ptr<std::atomic<int>> push_count) {
  TopicForwarder::LiveKitMethods livekit_methods;
  livekit_methods.is_room_available = []() { return true; };
  livekit_methods.publish_data_track = [push_count](const std::string&, const livekit::DataTrackSchemaId&)
      -> livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string> {
    auto writer = std::make_shared<TopicForwarder::DataTrackWriter>();
    writer->try_push = [push_count](const std::uint8_t*, std::size_t) {
      push_count->fetch_add(1);
      return livekit::Result<void, std::string>::success();
    };
    return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::success(std::move(writer));
  };
  livekit_methods.publish_video_track =
      [](const std::string&, int,
         int) -> livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string> {
    return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::failure("unused");
  };
  livekit_methods.schema = makeLiveKitMethods().schema;
  livekit_methods.schema.get_schema = [](const livekit::DataTrackSchemaId&, const std::string&) {
    return std::nullopt;
  };
  return livekit_methods;
}

TopicForwarder::LiveKitMethods makeFlakyLiveKitMethods(std::shared_ptr<std::atomic<int>> push_count,
                                                       std::shared_ptr<std::atomic<int>> remaining_failures) {
  TopicForwarder::LiveKitMethods livekit_methods;
  livekit_methods.is_room_available = []() { return true; };
  livekit_methods.publish_data_track = [push_count, remaining_failures](const std::string&,
                                                                        const livekit::DataTrackSchemaId&)
      -> livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string> {
    auto writer = std::make_shared<TopicForwarder::DataTrackWriter>();
    writer->try_push = [push_count, remaining_failures](const std::uint8_t*, std::size_t) {
      if (remaining_failures->fetch_sub(1) > 0) {
        return livekit::Result<void, std::string>::failure("backpressure");
      }
      push_count->fetch_add(1);
      return livekit::Result<void, std::string>::success();
    };
    return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::success(std::move(writer));
  };
  livekit_methods.publish_video_track =
      [](const std::string&, int,
         int) -> livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string> {
    return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::failure("unused");
  };
  livekit_methods.schema = makeLiveKitMethods().schema;
  livekit_methods.schema.get_schema = [](const livekit::DataTrackSchemaId&, const std::string&) {
    return std::nullopt;
  };
  return livekit_methods;
}

// LiveKit callbacks whose data-track writer records the most recent forwarded
// payload (in addition to counting pushes), so tests can assert which cached
// sample the rate timer emitted.
TopicForwarder::LiveKitMethods makeRecordingLiveKitMethods(std::shared_ptr<std::atomic<int>> push_count,
                                                           std::shared_ptr<std::vector<std::uint8_t>> last_payload) {
  TopicForwarder::LiveKitMethods livekit_methods;
  livekit_methods.is_room_available = []() { return true; };
  livekit_methods.publish_data_track = [push_count, last_payload](const std::string&, const livekit::DataTrackSchemaId&)
      -> livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string> {
    auto writer = std::make_shared<TopicForwarder::DataTrackWriter>();
    writer->try_push = [push_count, last_payload](const std::uint8_t* payload, std::size_t payload_size) {
      if (payload_size == 0U) {
        last_payload->clear();
      } else {
        last_payload->assign(payload, payload + payload_size);
      }
      push_count->fetch_add(1);
      return livekit::Result<void, std::string>::success();
    };
    return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::success(std::move(writer));
  };
  livekit_methods.publish_video_track =
      [](const std::string&, int,
         int) -> livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string> {
    return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::failure("unused");
  };
  livekit_methods.schema = makeLiveKitMethods().schema;
  livekit_methods.schema.get_schema = [](const livekit::DataTrackSchemaId&, const std::string&) {
    return std::nullopt;
  };
  return livekit_methods;
}

} // namespace

// A rate-capped topic forwards on arrival but drops samples that arrive within
// one period of the last forwarded one (ros-tooling/topic_tools `throttle
// messages`). A dense burst therefore collapses to far fewer forwarded samples
// than were published — most of the burst lands inside a single period.
TEST_F(TopicForwarderTest, RateCapDropsSamplesWithinPeriod) {
  auto push_count = std::make_shared<std::atomic<int>>(0);
  // 20 Hz cap -> one sample every 50 ms at most.
  TopicForwarder forwarder(makeRateCapOptions(20.0), nodeInterfaces(), makeCountingLiveKitMethods(push_count),
                           diagnostics_fns_);

  rclcpp::QoS pub_qos{rclcpp::KeepLast(50)};
  pub_qos.reliable();
  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", pub_qos);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1u));

  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1u; }));

  std_msgs::msg::String msg;
  msg.data = "x";
  constexpr int kSamples = 30;
  for (int i = 0; i < kSamples; ++i) {
    publisher->publish(msg);
  }

  // The burst is delivered in a tight window, so only the first sample (and at
  // most a couple more, if delivery straddles a period boundary) is forwarded.
  ASSERT_TRUE(spinUntil([&]() { return push_count->load() >= 1; }));
  spinUntil([]() { return false; }, 175ms);
  EXPECT_GE(push_count->load(), 1);
  EXPECT_LE(push_count->load(), 8);
  EXPECT_LT(push_count->load(), kSamples);
}

// The first sample received in a period is the one forwarded (not the newest):
// samples are gated on arrival, so once "first" passes, later samples arriving
// within the same period are dropped. Delivery is synchronized on the first
// forward so the subscriber's KEEP_LAST queue cannot silently drop "first"
// before the callback sees it.
TEST_F(TopicForwarderTest, RateCapForwardsFirstSampleInPeriod) {
  auto push_count = std::make_shared<std::atomic<int>>(0);
  auto last_payload = std::make_shared<std::vector<std::uint8_t>>();
  // 5 Hz cap -> 200 ms period, ample room to send the later samples in-period.
  TopicForwarder forwarder(makeRateCapOptions(5.0), nodeInterfaces(),
                           makeRecordingLiveKitMethods(push_count, last_payload), diagnostics_fns_);

  rclcpp::QoS pub_qos{rclcpp::KeepLast(10)};
  pub_qos.reliable();
  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", pub_qos);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1u));

  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1u; }));

  std_msgs::msg::String first_msg;
  first_msg.data = "first";
  publisher->publish(first_msg);

  // Wait until "first" has been forwarded, opening the period.
  ASSERT_TRUE(spinUntil([&]() { return push_count->load() >= 1; }));

  // "second" and "third" arrive within the same 200 ms period and are dropped.
  for (const auto* text : {"second", "third"}) {
    std_msgs::msg::String msg;
    msg.data = text;
    publisher->publish(msg);
  }
  spinUntil([]() { return false; }, 100ms);

  EXPECT_EQ(push_count->load(), 1);

  // The forwarded payload must decode to the first sample. Generic
  // subscriptions may include trailing CDR alignment padding that a direct
  // serialize_message() call omits, so compare deserialized content.
  ASSERT_FALSE(last_payload->empty());
  rclcpp::SerializedMessage serialized(last_payload->size());
  auto& rcl_msg = serialized.get_rcl_serialized_message();
  std::copy(last_payload->begin(), last_payload->end(), rcl_msg.buffer);
  rcl_msg.buffer_length = last_payload->size();

  rclcpp::Serialization<std_msgs::msg::String> serializer;
  std_msgs::msg::String forwarded_msg;
  serializer.deserialize_message(&serialized, &forwarded_msg);
  EXPECT_EQ(forwarded_msg.data, first_msg.data);
}

// Once a period elapses, the next arriving sample is forwarded again. An idle
// topic is never re-sent: without new input nothing is forwarded (the cap is
// not a rate floor).
TEST_F(TopicForwarderTest, RateCapForwardsAgainAfterPeriodElapses) {
  auto push_count = std::make_shared<std::atomic<int>>(0);
  // 20 Hz cap -> 50 ms period.
  TopicForwarder forwarder(makeRateCapOptions(20.0), nodeInterfaces(), makeCountingLiveKitMethods(push_count),
                           diagnostics_fns_);

  rclcpp::QoS pub_qos{rclcpp::KeepLast(10)};
  pub_qos.reliable();
  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", pub_qos);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1u));

  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1u; }));

  std_msgs::msg::String msg;
  msg.data = "x";
  publisher->publish(msg);
  ASSERT_TRUE(spinUntil([&]() { return push_count->load() >= 1; }));

  // Stay idle well past one period: no new samples arrive, so nothing more is
  // forwarded.
  spinUntil([]() { return false; }, 150ms);
  EXPECT_EQ(push_count->load(), 1);

  // A fresh sample after the period elapsed is forwarded.
  publisher->publish(msg);
  ASSERT_TRUE(spinUntil([&]() { return push_count->load() >= 2; }));
  EXPECT_EQ(push_count->load(), 2);
}

// A failed push is dropped, not retried: the throttle window advances when the
// sample is passed through, and there is no timer to re-attempt a failed send.
TEST_F(TopicForwarderTest, RateCapDropsFailedPushWithoutRetry) {
  auto push_count = std::make_shared<std::atomic<int>>(0);
  auto remaining_failures = std::make_shared<std::atomic<int>>(1);
  // 50 Hz -> 20 ms period; the single sample is passed through immediately.
  TopicForwarder forwarder(makeRateCapOptions(50.0), nodeInterfaces(),
                           makeFlakyLiveKitMethods(push_count, remaining_failures), diagnostics_fns_);

  rclcpp::QoS pub_qos{rclcpp::KeepLast(10)};
  pub_qos.reliable();
  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", pub_qos);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1u));

  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1u; }));

  std_msgs::msg::String msg;
  msg.data = "x";
  publisher->publish(msg);

  // The push fails once; with no new samples and no retry, nothing is forwarded.
  spinUntil([]() { return false; }, 150ms);
  EXPECT_EQ(push_count->load(), 0);
}

TEST_F(TopicForwarderTest, OutboundSkipsSampleWhenWriterCreationFails) {
  auto publish_attempts = std::make_shared<std::atomic<int>>(0);
  auto methods = makeLiveKitMethods();
  methods.publish_data_track = [publish_attempts](const std::string&, const livekit::DataTrackSchemaId&)
      -> livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string> {
    publish_attempts->fetch_add(1);
    return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::failure(
        "required schema unavailable");
  };
  TopicForwarder forwarder(makeRateCapOptions(std::nullopt), nodeInterfaces(), std::move(methods), diagnostics_fns_);

  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1U; }));

  std_msgs::msg::String msg;
  msg.data = "must not be forwarded";
  publisher->publish(msg);

  ASSERT_TRUE(spinUntil([&]() { return publish_attempts->load() >= 1; }));
  EXPECT_EQ(publish_attempts->load(), 1);
}

TEST_F(TopicForwarderTest, OutboundPausesWhileRoomIsUnavailable) {
  auto room_available = std::make_shared<std::atomic_bool>(false);
  auto push_count = std::make_shared<std::atomic<int>>(0);
  auto methods = makeCountingLiveKitMethods(push_count);
  methods.is_room_available = [room_available]() { return room_available->load(); };
  TopicForwarder forwarder(makeRateCapOptions(std::nullopt), nodeInterfaces(), std::move(methods), diagnostics_fns_);

  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1U; }));

  std_msgs::msg::String msg;
  msg.data = "paused";
  publisher->publish(msg);
  spinUntil([]() { return false; }, 100ms);
  EXPECT_EQ(push_count->load(), 0);

  room_available->store(true);
  msg.data = "connected";
  publisher->publish(msg);
  ASSERT_TRUE(spinUntil([&]() { return push_count->load() == 1; }));
}

// Without a configured cap, every delivered sample is forwarded. Publishing one
// at a time and spinning between sends keeps the samples from being coalesced by
// the reader's KEEP_LAST queue, isolating the "no throttling" behaviour under test.
TEST_F(TopicForwarderTest, UncappedTopicForwardsEverySample) {
  auto push_count = std::make_shared<std::atomic<int>>(0);
  TopicForwarder forwarder(makeRateCapOptions(std::nullopt), nodeInterfaces(), makeCountingLiveKitMethods(push_count),
                           diagnostics_fns_);

  rclcpp::QoS pub_qos{rclcpp::KeepLast(10)};
  pub_qos.reliable();
  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", pub_qos);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1u));

  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1u; }));

  std_msgs::msg::String msg;
  msg.data = "x";
  constexpr int kSamples = 4;
  for (int i = 0; i < kSamples; ++i) {
    publisher->publish(msg);
    ASSERT_TRUE(spinUntil([&]() { return push_count->load() >= i + 1; }));
  }

  EXPECT_EQ(push_count->load(), kSamples);
}

TEST_F(TopicForwarderTest, DiagnosticsReportOutboundInventoryAndPushFailures) {
  auto push_count = std::make_shared<std::atomic<int>>(0);
  auto remaining_failures = std::make_shared<std::atomic<int>>(1);
  TopicForwarder forwarder(makeRateCapOptions(std::nullopt), nodeInterfaces(),
                           makeFlakyLiveKitMethods(push_count, remaining_failures), diagnostics_fns_);

  auto publisher = node_->create_publisher<std_msgs::msg::String>("/allowed/data", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/data", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1U; }));

  diagnostic_updater::DiagnosticStatusWrapper pending_status;
  forwarder.populateStatus(pending_status);
  EXPECT_EQ(pending_status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(valueFor(pending_status, "outbound.data_tracks"), "1");
  EXPECT_EQ(valueFor(pending_status, "outbound.video_tracks"), "0");
  EXPECT_EQ(valueFor(pending_status, "outbound.subscriptions"), "1");
  EXPECT_EQ(valueFor(pending_status, "outbound.failures"), "0");
  // The pending writer raises the summary to ERROR but is no longer published as a field.
  EXPECT_FALSE(valueFor(pending_status, "outbound.data_tracks_pending_writer").has_value());
  EXPECT_FALSE(valueFor(pending_status, "outbound.image_tracks_pending_sink").has_value());

  std_msgs::msg::String msg;
  msg.data = "dropped by writer";
  publisher->publish(msg);
  ASSERT_TRUE(spinUntil([&]() { return remaining_failures->load() <= 0; }));

  diagnostic_updater::DiagnosticStatusWrapper failed_status;
  forwarder.populateStatus(failed_status);
  EXPECT_EQ(failed_status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  // The rejected push is the only outbound failure observed.
  EXPECT_EQ(valueFor(failed_status, "outbound.failures"), "1");
  EXPECT_FALSE(valueFor(failed_status, "outbound.push_failures").has_value());
  EXPECT_FALSE(valueFor(failed_status, "outbound.json_conversion_failures").has_value());
  EXPECT_FALSE(valueFor(failed_status, "outbound.subscription_create_failures").has_value());
}

TEST_F(TopicForwarderTest, DiagnosticsReportInboundRejectionsAndStoppedReaders) {
  auto options = makeOptions();
  options.preserve_id_topic_patterns = utils::compileRegexPatterns(std::vector<std::string>{"/remote/name"});
  TopicForwarder forwarder(std::move(options), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  TopicForwarder::RemoteDataTrackDescriptor not_allowed;
  not_allowed.sid = "not-allowed";
  not_allowed.track_name = "/blocked/topic";
  not_allowed.publisher_identity = "remote_robot";
  forwarder.onDataTrackPublished(std::move(not_allowed));

  TopicForwarder::RemoteDataTrackDescriptor no_type;
  no_type.sid = "no-type";
  no_type.track_name = "/remote/no_type";
  no_type.publisher_identity = "remote_robot";
  forwarder.onDataTrackPublished(std::move(no_type));

  TopicForwarder::RemoteDataTrackDescriptor bad_name;
  bad_name.sid = "bad-name";
  bad_name.track_name = "/remote/name";
  bad_name.schema = livekit::DataTrackSchemaId{"std_msgs/msg/String", livekit::DataTrackSchemaEncoding::JsonSchema};
  bad_name.frame_encoding = livekit::DataTrackFrameEncoding::Json;
  forwarder.onDataTrackPublished(std::move(bad_name));

  TopicForwarder::RemoteDataTrackDescriptor stopped_reader;
  stopped_reader.sid = "stopped-reader";
  stopped_reader.track_name = "/remote/stopped";
  stopped_reader.publisher_identity = "remote_robot";
  stopped_reader.schema =
      livekit::DataTrackSchemaId{"std_msgs/msg/String", livekit::DataTrackSchemaEncoding::JsonSchema};
  stopped_reader.frame_encoding = livekit::DataTrackFrameEncoding::Json;
  stopped_reader.subscribe =
      []() -> livekit::Result<std::shared_ptr<TopicForwarder::RemoteDataTrackStream>, std::string> {
    auto stream = std::make_shared<TopicForwarder::RemoteDataTrackStream>();
    stream->read = [](livekit::DataTrackFrame&) { return false; };
    stream->close = []() {};
    stream->terminal_error = []() { return std::optional<std::string>{"reader stopped"}; };
    return livekit::Result<std::shared_ptr<TopicForwarder::RemoteDataTrackStream>, std::string>::success(
        std::move(stream));
  };
  forwarder.onDataTrackPublished(std::move(stopped_reader));

  const auto reader_stopped = [&]() {
    std::lock_guard<std::mutex> lock(forwarder.inbound_data_track_states_mutex_);
    const auto state = forwarder.inbound_data_track_states_.find("stopped-reader");
    // Three synchronous track rejections, then the terminal error from this reader.
    return state != forwarder.inbound_data_track_states_.end() &&
           forwarder.diagnostic_state_.inbound_failures.load(std::memory_order_relaxed) == 4U &&
           !state->second->reader_thread_alive.load(std::memory_order_relaxed);
  };
  ASSERT_TRUE(spinUntil(reader_stopped));

  diagnostic_updater::DiagnosticStatusWrapper status;
  forwarder.populateStatus(status);
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(valueFor(status, "inbound.data_tracks"), "1");
  // One track rejected for each of: no ROS type, topic patterns, and name resolution,
  // plus the stream that ended with a terminal error.
  EXPECT_EQ(valueFor(status, "inbound.failures"), "4");
  // The stopped reader thread raises the summary to ERROR but is not published as a field.
  EXPECT_FALSE(valueFor(status, "inbound.reader_threads_alive").has_value());
  EXPECT_FALSE(valueFor(status, "inbound.tracks_rejected_no_type").has_value());
  EXPECT_FALSE(valueFor(status, "inbound.tracks_rejected_not_allowed").has_value());
  EXPECT_FALSE(valueFor(status, "inbound.tracks_rejected_name_resolution_failed").has_value());
  EXPECT_FALSE(valueFor(status, "inbound.publish_failures").has_value());
  EXPECT_FALSE(valueFor(status, "inbound.json_decode_failures").has_value());
  EXPECT_FALSE(valueFor(status, "inbound.empty_payload_drops").has_value());
  EXPECT_FALSE(valueFor(status, "inbound.terminal_errors").has_value());
  EXPECT_FALSE(valueFor(status, "inbound.last_terminal_error").has_value());
}

namespace {

constexpr char kVideoTrackName[] = "/camera/image_raw";

// One frame emitted by the scripted video stream.
struct ScriptedVideoFrame {
  std::optional<std::uint64_t> user_timestamp_us;
  std::optional<std::string> frame_id;
  livekit::VideoBufferType type{livekit::VideoBufferType::I420};
};

using VideoSubscribeFn = std::function<livekit::Result<std::shared_ptr<InboundVideoTrack::Stream>, std::string>()>;

// A live-track stand-in: emits @p frame every 10 ms until closed. Repeating the
// frame keeps the tests independent of when DDS matches the test subscriber.
VideoSubscribeFn makeScriptedVideoSubscribe(ScriptedVideoFrame frame, std::shared_ptr<std::atomic_bool> closed,
                                            std::shared_ptr<std::atomic<int>> subscribe_count = nullptr,
                                            std::shared_ptr<std::atomic<int>> read_count = nullptr) {
  return [frame = std::move(frame), closed = std::move(closed), subscribe_count = std::move(subscribe_count),
          read_count = std::move(read_count)]() {
    if (subscribe_count) {
      subscribe_count->fetch_add(1);
    }
    auto stream = std::make_shared<InboundVideoTrack::Stream>();
    stream->read = [frame, closed, read_count](livekit::VideoFrameEvent& event) {
      if (closed->load()) {
        return false;
      }
      if (read_count) {
        read_count->fetch_add(1);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      event.frame = livekit::VideoFrame::create(16, 16, frame.type);
      event.metadata.reset();
      if (frame.user_timestamp_us || frame.frame_id) {
        livekit::VideoFrameMetadata metadata;
        metadata.user_timestamp_us = frame.user_timestamp_us;
        if (frame.frame_id) {
          metadata.user_data = utils::encodeFrameIdUserData(*frame.frame_id);
        }
        event.metadata = std::move(metadata);
      }
      return !closed->load();
    };
    stream->close = [closed]() { closed->store(true); };
    return livekit::Result<std::shared_ptr<InboundVideoTrack::Stream>, std::string>::success(std::move(stream));
  };
}

TopicForwarder::Options makeVideoOptions(const bool preserve_id = false) {
  auto options = makeOptions();
  options.incoming_media_topics = {{kVideoTrackName, TopicForwarder::IncomingMediaTopic{preserve_id}}};
  return options;
}

// Collects CompressedImage samples delivered to a test subscription.
struct CompressedImageInbox {
  std::mutex mutex;
  std::vector<sensor_msgs::msg::CompressedImage> messages;
  rmw_gid_t publisher_gid{};

  std::size_t size() {
    const std::lock_guard<std::mutex> lock(mutex);
    return messages.size();
  }
};

rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr subscribeInbox(
    const std::shared_ptr<rclcpp::Node>& node, const std::string& topic, CompressedImageInbox& inbox) {
  return node->create_subscription<sensor_msgs::msg::CompressedImage>(
      topic, 10,
      [&inbox](const sensor_msgs::msg::CompressedImage::ConstSharedPtr& msg, const rclcpp::MessageInfo& info) {
        const std::lock_guard<std::mutex> lock(inbox.mutex);
        inbox.messages.push_back(*msg);
        inbox.publisher_gid = info.get_rmw_message_info().publisher_gid;
      });
}

} // namespace

TEST_F(TopicForwarderTest, InboundVideoPublishesJpegOnTrackTopic) {
  TopicForwarder forwarder(makeVideoOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);
  CompressedImageInbox inbox;
  auto subscription = subscribeInbox(node_, kVideoTrackName, inbox);

  auto closed = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge";
  descriptor.subscribe = makeScriptedVideoSubscribe({}, closed);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));

  ASSERT_TRUE(spinUntil([&]() { return inbox.size() >= 1U; }));
  {
    const std::lock_guard<std::mutex> lock(inbox.mutex);
    const auto& msg = inbox.messages.front();
    EXPECT_EQ(msg.format, "jpeg");
    ASSERT_GE(msg.data.size(), 2U);
    EXPECT_EQ(msg.data[0], 0xFF);
    EXPECT_EQ(msg.data[1], 0xD8);
  }

  diagnostic_updater::DiagnosticStatusWrapper status;
  forwarder.populateStatus(status);
  EXPECT_EQ(valueFor(status, "inbound.video_tracks"), "1");
}

TEST_F(TopicForwarderTest, InboundVideoNamingMatchesDataTracks) {
  for (const auto* track_name : {"/camera/image_raw", "camera/image_raw", "/camera/image_raw/compressed",
                                 "camera/image_raw/compressed", "/compressed"}) {
    for (const bool preserve_id : {false, true}) {
      SCOPED_TRACE(track_name);
      SCOPED_TRACE(preserve_id);
      auto options = makeOptions();
      options.incoming_media_topics = {
          {*utils::normalizeTrackTopicName(track_name), TopicForwarder::IncomingMediaTopic{preserve_id}}};
      TopicForwarder forwarder(std::move(options), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);
      TopicForwarder::RemoteVideoTrackDescriptor descriptor;
      descriptor.track_name = track_name;
      descriptor.publisher_identity = "edge-robot";
      const auto expected = preserve_id ? utils::liveKitToRosTopicName(descriptor.publisher_identity, track_name)
                                        : utils::liveKitToRosTopicName(track_name);
      EXPECT_EQ(forwarder.resolveInboundVideoTopic(descriptor), expected);
    }
  }
}

TEST_F(TopicForwarderTest, InboundVideoPreserveIdPrefixesTopic) {
  TopicForwarder forwarder(makeVideoOptions(true), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  auto closed = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge-robot";
  descriptor.subscribe = makeScriptedVideoSubscribe({}, closed);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));

  EXPECT_TRUE(waitForPublishers("/edge_robot/camera/image_raw", 1U));
  EXPECT_EQ(node_->get_publishers_info_by_topic(kVideoTrackName).size(), 0U);
}

TEST_F(TopicForwarderTest, InboundVideoIgnoresTracksWithoutExactMatch) {
  auto options = makeOptions();
  // A regex entry is kept literally for video tracks, so it never matches.
  options.incoming_media_topics = {{"/camera/.*", TopicForwarder::IncomingMediaTopic{}}};
  TopicForwarder forwarder(std::move(options), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  auto closed = std::make_shared<std::atomic_bool>(false);
  auto subscribe_count = std::make_shared<std::atomic<int>>(0);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge";
  descriptor.subscribe = makeScriptedVideoSubscribe({}, closed, subscribe_count);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));

  EXPECT_EQ(subscribe_count->load(), 0);
  {
    const std::lock_guard<std::mutex> lock(forwarder.inbound_video_tracks_mutex_);
    EXPECT_TRUE(forwarder.inbound_video_tracks_.empty());
  }
  // A video track that nobody configured is not a failure.
  EXPECT_EQ(forwarder.diagnostic_state_.inbound_failures.load(), 0U);
}

TEST_F(TopicForwarderTest, InboundVideoUsesSenderStampAndFrameId) {
  TopicForwarder forwarder(makeVideoOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);
  CompressedImageInbox inbox;
  auto subscription = subscribeInbox(node_, kVideoTrackName, inbox);

  ScriptedVideoFrame frame;
  frame.user_timestamp_us = 1'700'000'123'456U;
  frame.frame_id = "camera_optical_frame";
  auto closed = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge";
  descriptor.subscribe = makeScriptedVideoSubscribe(frame, closed);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));

  ASSERT_TRUE(spinUntil([&]() { return inbox.size() >= 1U; }));
  {
    const std::lock_guard<std::mutex> lock(inbox.mutex);
    const auto& header = inbox.messages.front().header;
    EXPECT_EQ(header.stamp.sec, 1'700'000);
    EXPECT_EQ(header.stamp.nanosec, 123'456'000U);
    EXPECT_EQ(header.frame_id, "camera_optical_frame");
  }
  EXPECT_EQ(forwarder.diagnostic_state_.inbound_video.stamp_fallbacks.load(), 0U);
}

TEST_F(TopicForwarderTest, InboundVideoFallsBackToLocalStampAndTrackFrameId) {
  TopicForwarder forwarder(makeVideoOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);
  CompressedImageInbox inbox;
  auto subscription = subscribeInbox(node_, kVideoTrackName, inbox);
  const auto before = node_->get_clock()->now();

  auto closed = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "browser";
  descriptor.subscribe = makeScriptedVideoSubscribe({}, closed);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));

  ASSERT_TRUE(spinUntil([&]() { return inbox.size() >= 1U; }));
  {
    const std::lock_guard<std::mutex> lock(inbox.mutex);
    const auto& header = inbox.messages.front().header;
    EXPECT_GE(rclcpp::Time(header.stamp, before.get_clock_type()), before);
    EXPECT_EQ(header.frame_id, "camera/image_raw");
  }

  diagnostic_updater::DiagnosticStatusWrapper status;
  forwarder.populateStatus(status);
  const auto fallbacks = valueFor(status, "inbound.video_stamp_fallbacks");
  ASSERT_TRUE(fallbacks.has_value());
  EXPECT_GE(std::stoull(*fallbacks), 1U);
}

TEST_F(TopicForwarderTest, InboundVideoUnsubscribeStopsReaderAndPublisher) {
  TopicForwarder forwarder(makeVideoOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  auto closed = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge";
  descriptor.subscribe = makeScriptedVideoSubscribe({}, closed);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));
  ASSERT_TRUE(waitForPublishers(kVideoTrackName, 1U));

  forwarder.onVideoTrackUnsubscribed("video-sid");

  EXPECT_TRUE(closed->load());
  {
    const std::lock_guard<std::mutex> lock(forwarder.inbound_video_tracks_mutex_);
    EXPECT_TRUE(forwarder.inbound_video_tracks_.empty());
  }
  EXPECT_TRUE(waitForPublishers(kVideoTrackName, 0U));
  // Unsubscribing an unknown SID is a no-op.
  forwarder.onVideoTrackUnsubscribed("video-sid");
}

TEST_F(TopicForwarderTest, InboundVideoPublisherIsTreatedAsInboundPublication) {
  TopicForwarder forwarder(makeVideoOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);
  CompressedImageInbox inbox;
  auto subscription = subscribeInbox(node_, kVideoTrackName, inbox);

  auto closed = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge";
  descriptor.subscribe = makeScriptedVideoSubscribe({}, closed);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));
  ASSERT_TRUE(spinUntil([&]() { return inbox.size() >= 1U; }));

  rmw_message_info_t from_track{};
  {
    const std::lock_guard<std::mutex> lock(inbox.mutex);
    from_track.publisher_gid = inbox.publisher_gid;
  }
  EXPECT_TRUE(forwarder.isInboundPublication(rclcpp::MessageInfo(from_track)));

  auto local_publisher = node_->create_publisher<sensor_msgs::msg::CompressedImage>(kVideoTrackName, 10);
  rmw_message_info_t from_local{};
  from_local.publisher_gid = local_publisher->get_gid();
  EXPECT_FALSE(forwarder.isInboundPublication(rclcpp::MessageInfo(from_local)));
}

TEST_F(TopicForwarderTest, InboundVideoTrackOwnsItsBufferWriterGids) {
  auto publisher = node_->create_publisher<sensor_msgs::msg::CompressedImage>(kVideoTrackName, 10);
  // A stand-in for the hidden "_buf_cpu" writer GID that Lyrical adds.
  std::array<std::uint8_t, RMW_GID_STORAGE_SIZE> buffer_writer_gid{};
  buffer_writer_gid.fill(0xAB);
  InboundVideoTrack::Options options;
  options.ros_topic_name = kVideoTrackName;
  options.buffer_writer_gids = {buffer_writer_gid};
  InboundVideoTrack::Counters counters;
  const InboundVideoTrack track(
      std::move(options), std::make_shared<InboundVideoTrack::Stream>(), publisher, node_->get_clock(),
      node_->get_logger(), []() { return true; }, counters);

  EXPECT_TRUE(track.ownsPublisher(publisher->get_gid()));
  // Received GIDs always carry the rmw implementation identifier.
  rmw_gid_t from_buffer_writer = publisher->get_gid();
  std::copy(buffer_writer_gid.begin(), buffer_writer_gid.end(), from_buffer_writer.data);
  EXPECT_TRUE(track.ownsPublisher(from_buffer_writer));
  auto other_publisher = node_->create_publisher<sensor_msgs::msg::CompressedImage>(kVideoTrackName, 10);
  EXPECT_FALSE(track.ownsPublisher(other_publisher->get_gid()));
}

TEST_F(TopicForwarderTest, InboundVideoCountsEncodeFailures) {
  TopicForwarder forwarder(makeVideoOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);
  // Frames are only encoded while the topic has a subscriber.
  CompressedImageInbox inbox;
  auto subscription = subscribeInbox(node_, kVideoTrackName, inbox);

  ScriptedVideoFrame frame;
  frame.type = livekit::VideoBufferType::RGBA;
  auto closed = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge";
  descriptor.subscribe = makeScriptedVideoSubscribe(frame, closed);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));

  ASSERT_TRUE(spinUntil([&]() { return forwarder.diagnostic_state_.inbound_video.failures.load() >= 1U; }));

  diagnostic_updater::DiagnosticStatusWrapper status;
  forwarder.populateStatus(status);
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  const auto failures = valueFor(status, "inbound.failures");
  ASSERT_TRUE(failures.has_value());
  EXPECT_GE(std::stoull(*failures), 1U);
}

TEST_F(TopicForwarderTest, InboundVideoPausesWithoutSubscribersAndResumes) {
  TopicForwarder forwarder(makeVideoOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  auto calls_mutex = std::make_shared<std::mutex>();
  auto enable_calls = std::make_shared<std::vector<bool>>();
  const auto calls = [&]() {
    const std::lock_guard<std::mutex> lock(*calls_mutex);
    return *enable_calls;
  };
  auto closed = std::make_shared<std::atomic_bool>(false);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge";
  descriptor.subscribe = makeScriptedVideoSubscribe({}, closed);
  descriptor.set_enabled = [calls_mutex, enable_calls](const bool enabled) {
    const std::lock_guard<std::mutex> lock(*calls_mutex);
    enable_calls->push_back(enabled);
    return true;
  };
  ASSERT_TRUE(forwarder.onVideoTrackSubscribed(descriptor));

  // No ROS subscriber: the track pauses once, and a repeated check is a no-op.
  forwarder.updateInboundVideoDemand();
  forwarder.updateInboundVideoDemand();
  EXPECT_EQ(calls(), (std::vector<bool>{false}));
  diagnostic_updater::DiagnosticStatusWrapper paused_status;
  forwarder.populateStatus(paused_status);
  EXPECT_EQ(valueFor(paused_status, "inbound.video_tracks_paused"), "1");

  // A subscriber appears: the track resumes.
  CompressedImageInbox inbox;
  auto subscription = subscribeInbox(node_, kVideoTrackName, inbox);
  ASSERT_TRUE(spinUntil([&]() {
    forwarder.updateInboundVideoDemand();
    return calls().size() == 2U;
  }));
  EXPECT_EQ(calls(), (std::vector<bool>{false, true}));
  diagnostic_updater::DiagnosticStatusWrapper resumed_status;
  forwarder.populateStatus(resumed_status);
  EXPECT_EQ(valueFor(resumed_status, "inbound.video_tracks_paused"), "0");
}

TEST_F(TopicForwarderTest, InboundVideoSkipsEncodingWithoutSubscribers) {
  TopicForwarder forwarder(makeVideoOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  // Every frame would fail to encode, so any encode attempt shows as a failure.
  ScriptedVideoFrame frame;
  frame.type = livekit::VideoBufferType::RGBA;
  auto closed = std::make_shared<std::atomic_bool>(false);
  auto read_count = std::make_shared<std::atomic<int>>(0);
  TopicForwarder::RemoteVideoTrackDescriptor descriptor;
  descriptor.sid = "video-sid";
  descriptor.track_name = kVideoTrackName;
  descriptor.publisher_identity = "edge";
  descriptor.subscribe = makeScriptedVideoSubscribe(frame, closed, nullptr, read_count);
  forwarder.onVideoTrackSubscribed(std::move(descriptor));

  ASSERT_TRUE(spinUntil([&]() { return read_count->load() >= 5; }));
  EXPECT_EQ(forwarder.diagnostic_state_.inbound_video.failures.load(), 0U);
  EXPECT_EQ(forwarder.diagnostic_state_.inbound_video.stamp_fallbacks.load(), 0U);
}

namespace {

// Records what the outbound video sink receives for each captured frame.
struct VideoSinkRecord {
  std::mutex mutex;
  int captures{0};
  std::int64_t timestamp_us{0};
  std::optional<std::string> frame_id;
  std::vector<std::string> track_names;
  int width{0};
  int height{0};
  livekit::VideoBufferType frame_type{livekit::VideoBufferType::RGBA};
};

TopicForwarder::LiveKitMethods makeVideoRecordingLiveKitMethods(std::shared_ptr<VideoSinkRecord> record) {
  auto livekit_methods = makeLiveKitMethods();
  livekit_methods.publish_video_track =
      [record](const std::string& track_name, int width,
               int height) -> livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string> {
    {
      const std::lock_guard<std::mutex> lock(record->mutex);
      record->track_names.push_back(track_name);
      record->width = width;
      record->height = height;
    }
    auto sink = std::make_shared<TopicForwarder::VideoTrackSink>();
    sink->width = width;
    sink->height = height;
    sink->capture_frame = [record](const livekit::VideoFrame& frame, const TopicForwarder::VideoFrameStamp& stamp) {
      const std::lock_guard<std::mutex> lock(record->mutex);
      ++record->captures;
      record->frame_type = frame.type();
      record->timestamp_us = stamp.timestamp_us;
      record->frame_id = stamp.frame_id ? std::optional<std::string>(*stamp.frame_id) : std::nullopt;
    };
    return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::success(std::move(sink));
  };
  return livekit_methods;
}

sensor_msgs::msg::Image makeRgbImage(const std::string& frame_id) {
  sensor_msgs::msg::Image image;
  image.header.stamp.sec = 12;
  image.header.stamp.nanosec = 345'678'000U;
  image.header.frame_id = frame_id;
  image.width = 2;
  image.height = 2;
  image.encoding = "rgb8";
  image.step = 6;
  image.data.assign(12U, 128U);
  return image;
}

} // namespace

TEST_F(TopicForwarderTest, OutboundVideoSendsImageStampAndFrameId) {
  auto record = std::make_shared<VideoSinkRecord>();
  TopicForwarder forwarder(makeOptions(), nodeInterfaces(), makeVideoRecordingLiveKitMethods(record), diagnostics_fns_);

  rclcpp::QoS pub_qos{rclcpp::KeepLast(10)};
  pub_qos.reliable();
  auto publisher = node_->create_publisher<sensor_msgs::msg::Image>("/allowed/image", pub_qos);
  ASSERT_TRUE(waitForPublishers("/allowed/image", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1U; }));

  publisher->publish(makeRgbImage("camera_optical_frame"));
  ASSERT_TRUE(spinUntil([&]() {
    const std::lock_guard<std::mutex> lock(record->mutex);
    return record->captures == 1;
  }));
  {
    const std::lock_guard<std::mutex> lock(record->mutex);
    EXPECT_EQ(record->timestamp_us, 12'345'678);
    EXPECT_EQ(record->frame_id, "camera_optical_frame");
  }

  // A frame_id too long for the metadata is left out, not truncated.
  publisher->publish(makeRgbImage(std::string(utils::kMaxFrameIdUserDataLength + 1U, 'a')));
  ASSERT_TRUE(spinUntil([&]() {
    const std::lock_guard<std::mutex> lock(record->mutex);
    return record->captures == 2;
  }));
  const std::lock_guard<std::mutex> lock(record->mutex);
  EXPECT_FALSE(record->frame_id.has_value());
}

namespace {

// A JPEG CompressedImage of a 16x8 gray frame, as image_transport publishes it.
sensor_msgs::msg::CompressedImage makeJpegImage(const std::string& format) {
  auto i420 = livekit::VideoFrame::create(16, 8, livekit::VideoBufferType::I420);
  std::fill(i420.data(), i420.data() + i420.dataSize(), std::uint8_t{128});
  utils::JpegEncoder encoder;
  sensor_msgs::msg::CompressedImage image;
  EXPECT_TRUE(encoder.encodeI420(i420, image.data));
  image.header.stamp.sec = 1'769'886'345;
  image.header.stamp.nanosec = 745'156'000U;
  image.header.frame_id = "cam0";
  image.format = format;
  return image;
}

} // namespace

TEST_F(TopicForwarderTest, OutboundCompressedImagePreservesTopicName) {
  auto record = std::make_shared<VideoSinkRecord>();
  TopicForwarder forwarder(makeOptions(), nodeInterfaces(), makeVideoRecordingLiveKitMethods(record), diagnostics_fns_);

  auto publisher = node_->create_publisher<sensor_msgs::msg::CompressedImage>("/allowed/cam/image_raw/compressed", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/cam/image_raw/compressed", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1U; }));

  publisher->publish(makeJpegImage("bgr8; jpeg compressed bgr8"));
  ASSERT_TRUE(spinUntil([&]() {
    const std::lock_guard<std::mutex> lock(record->mutex);
    return record->captures == 1;
  }));
  const std::lock_guard<std::mutex> lock(record->mutex);
  EXPECT_EQ(record->track_names, (std::vector<std::string>{"/allowed/cam/image_raw/compressed"}));
  EXPECT_EQ(record->width, 16);
  EXPECT_EQ(record->height, 8);
  // 4:2:0 JPEG decodes straight to I420.
  EXPECT_EQ(record->frame_type, livekit::VideoBufferType::I420);
  EXPECT_EQ(record->timestamp_us, 1'769'886'345'745'156);
  EXPECT_EQ(record->frame_id, "cam0");
}

TEST_F(TopicForwarderTest, OutboundCompressedImageSkipsNonJpegFormats) {
  auto record = std::make_shared<VideoSinkRecord>();
  TopicForwarder forwarder(makeOptions(), nodeInterfaces(), makeVideoRecordingLiveKitMethods(record), diagnostics_fns_);

  auto publisher = node_->create_publisher<sensor_msgs::msg::CompressedImage>("/allowed/cam/compressed", 10);
  ASSERT_TRUE(waitForPublishers("/allowed/cam/compressed", 1U));
  reconcileFromGraph(forwarder);
  ASSERT_TRUE(spinUntil([&]() { return publisher->get_subscription_count() >= 1U; }));

  publisher->publish(makeJpegImage("png"));
  ASSERT_TRUE(spinUntil([&]() { return forwarder.diagnostic_state_.outbound_failures.load() >= 1U; }));
  const std::lock_guard<std::mutex> lock(record->mutex);
  EXPECT_EQ(record->captures, 0);
  EXPECT_TRUE(record->track_names.empty());
}

TEST_F(TopicForwarderTest, OutboundRawAndCompressedImagesHaveDistinctTrackNames) {
  TopicForwarder forwarder(makeOptions(), nodeInterfaces(), makeLiveKitMethods(), diagnostics_fns_);

  forwarder.createImageSubscriber("/allowed/cam");
  forwarder.createCompressedImageSubscriber("/allowed/cam/compressed");
  forwarder.createCompressedImageSubscriber("/allowed/cam/compressed");

  const std::lock_guard<std::mutex> lock(forwarder.outbound_topics_mutex_);
  EXPECT_EQ(forwarder.subscriptions_.count("/allowed/cam"), 1U);
  EXPECT_EQ(forwarder.subscriptions_.count("/allowed/cam/compressed"), 1U);
  EXPECT_EQ(forwarder.image_topic_states_.at("/allowed/cam")->track_name, "/allowed/cam");
  EXPECT_EQ(forwarder.image_topic_states_.at("/allowed/cam/compressed")->track_name, "/allowed/cam/compressed");
  EXPECT_EQ(forwarder.diagnostic_state_.outbound_failures.load(), 0U);
}

} // namespace ros_portal
