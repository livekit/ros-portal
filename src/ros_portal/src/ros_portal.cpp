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

#include "ros_portal/ros_portal.hpp"

#include <livekit/audio_source.h>
#include <livekit/capture/capture_source.h>
#include <livekit/data_track_options.h>
#include <livekit/data_track_schema.h>
#include <livekit/data_track_stream.h>
#include <livekit/livekit.h>
#include <livekit/local_audio_track.h>
#include <livekit/local_data_track.h>
#include <livekit/local_participant.h>
#include <livekit/local_video_track.h>
#include <livekit/remote_data_track.h>
#include <livekit/remote_participant.h>
#include <livekit/remote_track_publication.h>
#include <livekit/room.h>
#include <livekit/rpc_error.h>
#include <livekit/track.h>
#include <livekit/video_source.h>

#include <algorithm>
#include <chrono>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_status_wrapper.hpp>
#include <exception>
#include <filesystem>
#include <future>
#include <mutex>
#include <optional>
#include <rclcpp_components/register_node_macro.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ros_portal/capture_source_factory.hpp"
#include "ros_portal/cli/manager.hpp"
#include "ros_portal/connection/connection_manager.hpp"
#include "ros_portal/diagnostics/build_info.hpp"
#include "ros_portal/diagnostics/diagnostics_fns.hpp"
#include "ros_portal/distro_adapter.hpp"
#include "ros_portal/graph/graph_manager.hpp"
#include "ros_portal/latched_topic_forwarder.hpp"
#include "ros_portal/service_forwarder.hpp"
#include "ros_portal/token_loader.hpp"
#include "ros_portal/topic_forwarder.hpp"
#include "ros_portal/utils/agent_dispatch.hpp"
#include "ros_portal/utils/config_mapping.hpp"
#include "ros_portal/utils/generic_subscription.hpp"
#include "ros_portal/utils/ros_utils.hpp"
#include "ros_portal/utils/video_frame_metadata.hpp"
#include "ros_portal/video_source_manager.hpp"
#include "ros_portal_config/config/config_parser.hpp"

namespace ros_portal {

namespace {

/// ROS type published by livekit_wakeword_ros.
constexpr char kWakewordDetectionType[] = "livekit_wakeword_msgs/msg/Detection";

/// Return whether a remote agent participant is in the room.
bool roomHasAgent(const livekit::Room& room) {
  const auto participants = room.remoteParticipants();
  return std::any_of(participants.begin(), participants.end(), [](const auto& weak_participant) {
    const auto participant = weak_participant.lock();
    return participant && participant->kind() == livekit::ParticipantKind::Agent;
  });
}

/// Diagnostic task name for node lifecycle and shared infrastructure.
constexpr char kRosPortalStatusDiagnosticTaskName[] = "ros_portal_status";

} // namespace

RosPortal::LiveKitRuntime::LiveKitRuntime() {
  if (!livekit::initialize(livekit::LogLevel::Info)) {
    throw std::runtime_error("livekit::initialize() failed.");
  }
}

RosPortal::LiveKitRuntime::~LiveKitRuntime() { livekit::shutdown(); }

RosPortal::RosPortal(const rclcpp::NodeOptions& options)
    : rclcpp::Node("ros_portal", options), livekit_runtime_(), initialized_(false), shutting_down_(false) {
  this->declare_parameter<std::string>("config_path", "");
  const std::vector<std::string> kEmptyStringVec{};
  this->declare_parameter<int>("min_qos_depth", static_cast<int>(kDefaultMinQosDepth));
  this->declare_parameter<int>("max_qos_depth", static_cast<int>(kDefaultMaxQosDepth));
  this->declare_parameter("best_effort_qos_topics", rclcpp::ParameterValue(kEmptyStringVec));

  {
    const std::lock_guard<std::mutex> lock(diagnostic_state_.metadata_mutex);
    const auto config_path = this->get_parameter("config_path").as_string();
    diagnostic_state_.config_path = config_path.empty() ? "default" : config_path;
  }
  initializeDiagnostics();
  try {
    if (!initialize()) {
      throw std::runtime_error("Failed to initialize ROS Portal");
    }
  } catch (...) {
    shutdown();
    throw;
  }
}

bool RosPortal::initialize() {
  if (initialized_.load(std::memory_order_relaxed)) {
    RCLCPP_WARN(this->get_logger(), "ROS Portal is already initialized");
    return true;
  }

  initializeDiagnostics();
  shutting_down_.store(false, std::memory_order_relaxed);

  const auto config_path = std::filesystem::path(this->get_parameter("config_path").as_string());
  {
    const std::lock_guard<std::mutex> lock(diagnostic_state_.metadata_mutex);
    diagnostic_state_.config_path = config_path.empty() ? "default" : config_path.string();
  }
  const auto config = utils::parseRosPortalConfig(config_path, this->get_logger());
  if (!config) {
    RCLCPP_FATAL(this->get_logger(), "Failed to parse ROS Portal config");
    return false;
  }

  ros_threads_ = config->ros_threads;
  room_session_ended_.store(false);
  room_session_prepared_ = false;
  room_components_started_ = false;
  topic_forwarder_.reset();
  diagnostic_state_.topic_forwarder_active.store(false, std::memory_order_relaxed);
  latched_topic_forwarder_.reset();
  build_info_diagnostics_.reset();
  build_info_diagnostics_ = std::make_unique<diagnostics::BuildInfoDiagnostics>(makeDiagnosticsFns());

  reentrant_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  min_qos_depth_ = static_cast<size_t>(this->get_parameter("min_qos_depth").as_int());
  max_qos_depth_ = static_cast<size_t>(this->get_parameter("max_qos_depth").as_int());
  topics_ = config->topics;
  const auto agent_topics = utils::agentTopicConfigs(config->agents);
  topics_.insert(topics_.end(), agent_topics.begin(), agent_topics.end());
  agent_session_ = config->agents.empty() ? nullptr : std::make_unique<AgentSession>(config->agents);
  enable_all_ros_topic_stats_ = config->enable_all_ros_topic_stats;
  const auto latched_options = utils::latchedTopicForwarderOptions(topics_, enable_all_ros_topic_stats_);
  {
    const std::lock_guard<std::mutex> lock(diagnostic_state_.metadata_mutex);
    if (!latched_options.outbound_topics.empty() || !latched_options.inbound_topics.empty()) {
      diagnostic_state_.latched_topic_forwarder_active.emplace(false);
    } else {
      diagnostic_state_.latched_topic_forwarder_active.reset();
    }
  }
  video_sources_ = config->video_sources;

  RCLCPP_INFO(this->get_logger(), "%zu configured topic routes, QoS depth range: [%zu, %zu], ros_threads: %d",
              config->topics.size(), min_qos_depth_, max_qos_depth_, ros_threads_);

  const TokenLoader token_loader;
  // Fail fast if environment isn't configured correctly
  if (!token_loader.valid()) {
    return false;
  }

  // livekit_runtime_ keeps the SDK alive until all room resources are released.
  room_ = std::make_unique<livekit::Room>();
  if (!room_) {
    RCLCPP_FATAL(this->get_logger(), "Failed to create LiveKit room");
    return false;
  }
  // Warning: avoid doing ROS operations in delegate callbacks
  shutting_down_.store(false, std::memory_order_relaxed);
  room_->setDelegate(this);

  livekit::RoomOptions room_options;
  room_options.auto_subscribe = true;
  room_options.dynacast = true;
  // ROS Portal owns retry cadence. Disable the Rust SDK's immediate inner join
  // retries so each 1 Hz manager tick represents one connection attempt.
  room_options.join_retries = 0U;
  room_options.single_peer_connection = false;
  // Identify ROS Portal to the server as an SDK layered on top of the C++ SDK,
  // using the version of this build rather than a hardcoded string. Immutable
  // for the process, so the retry lambda below can capture it by value.
  const std::string other_sdks = diagnostics::formatOtherSdks(diagnostics::collectBuildInfo());
  room_options.other_sdks = other_sdks;
  RCLCPP_DEBUG(this->get_logger(), "LiveKit client info other_sdks: %s", other_sdks.c_str());

  ConnectionManager::Methods connection_methods;
  connection_methods.try_connect = [this, token_loader, room_options]() {
    if (!room_) {
      return false;
    }

    // Note: Tokens are only loaded/fetched during initial room connect.
    // Connection manager handles SDK reconnect to existing room
    const auto credentials = token_loader.load();
    if (!credentials) {
      return false;
    }
    return room_->connect(credentials->server_url, credentials->participant_token, room_options);
  };
  connection_manager_ = std::make_unique<ConnectionManager>(
      std::move(connection_methods), this->get_logger().get_child("connection"), makeDiagnosticsFns());
  diagnostic_state_.connection_manager_active.store(connection_manager_ != nullptr, std::memory_order_relaxed);
  room_operations_enabled_ = connection_manager_->operationsEnabledFlag();

  const auto services_qos = servicesQos();
  list_participants_service_ = this->create_service<ros_portal_msgs::srv::ListParticipants>(
      "ros_portal/list_participants",
      [this](const ros_portal_msgs::srv::ListParticipants::Request::SharedPtr&,
             const ros_portal_msgs::srv::ListParticipants::Response::SharedPtr& response) {
        listParticipants(*response);
      },
      services_qos, reentrant_callback_group_);

  wakeword_subscriptions_.clear();
  agent_token_loader_.reset();
  if (agent_session_) {
    agent_token_loader_.emplace(token_loader);
    rclcpp::SubscriptionOptions wakeword_options;
    wakeword_options.callback_group = reentrant_callback_group_;
    auto node_parameters = this->get_node_parameters_interface();
    auto node_topics = this->get_node_topics_interface();
    const auto& agents = agent_session_->agents();
    for (std::size_t index = 0; index < agents.size(); ++index) {
      wakeword_subscriptions_.push_back(utils::createGenericSubscription(
          node_parameters, node_topics, this->get_node_timers_interface(), agents[index].wakeword_topic,
          kWakewordDetectionType, rclcpp::QoS(10),
          [this, index](const std::shared_ptr<rclcpp::SerializedMessage>&, const rclcpp::MessageInfo&) {
            onWakeword(index);
          },
          wakeword_options));
      RCLCPP_INFO(this->get_logger(), "Dispatching agent '%s' through '%s' on wake words from '%s'",
                  agents[index].name.c_str(), agents[index].dispatch_url.c_str(), agents[index].wakeword_topic.c_str());
    }
  }

  try {
    graph::GraphManager::Callbacks graph_callbacks{
        [this](const TopicNamesAndTypes& topics) { return reconcileGraphTopics(topics); },
        [this]() {
          const std::lock_guard<std::mutex> lock(room_components_mutex_);
          return topic_forwarder_ ? topic_forwarder_->nextExpiryDeadline()
                                  : std::optional<std::chrono::steady_clock::time_point>{};
        },
        [this]() { reapInactiveSubscriptions(); },
        [this](bool active) { diagnostic_state_.graph_discovery_active.store(active, std::memory_order_relaxed); },
    };
    graph_manager_ = std::make_unique<graph::GraphManager>(
        graph::GraphManager::NodeInterfaces{
            this->get_node_base_interface(),
            this->get_node_graph_interface(),
            this->get_node_logging_interface(),
        },
        std::move(graph_callbacks));
  } catch (const std::exception& error) {
    RCLCPP_FATAL(this->get_logger(), "Failed to configure ROS graph discovery: %s", error.what());
    return false;
  }

  // Room::connect() may emit events for data tracks that were already
  // published. Install the forwarder before the first connection attempt so
  // those events are not dropped while the receiver joins the room. The
  // forwarder captures graph_manager_'s snapshot provider, so construct the
  // manager before this call and start its worker only after setup completes.
  if (!initializeTopicForwarder(topics_)) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize topic forwarder");
    return false;
  }

  if (!initializeServiceForwarder(config->services)) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize service forwarder");
    return false;
  }

  try {
    graph_manager_->start();
  } catch (const std::exception& error) {
    RCLCPP_FATAL(this->get_logger(), "Failed to start ROS graph discovery: %s", error.what());
    return false;
  }

  connection_timer_ = this->create_wall_timer(
      ConnectionManager::kRetryInterval, [this]() { pollConnection(); }, reentrant_callback_group_);

  // Network IO starts only when the executor services the connection timer.
  initialized_.store(true, std::memory_order_relaxed);
  RCLCPP_INFO(this->get_logger(), "ROS Portal initialized");
  return true;
}

RosPortal::~RosPortal() { shutdown(); }

void RosPortal::shutdown() {
  const std::lock_guard<std::mutex> shutdown_lock(shutdown_mutex_);
  shutting_down_.store(true, std::memory_order_relaxed);
  list_participants_service_.reset();
  wakeword_subscriptions_.clear();
  if (diagnostics_updater_) {
    // Publish the lifecycle transition before the updater and component tasks
    // are dismantled; otherwise the brief shutting-down state is rarely visible.
    diagnostics_updater_->force_update();
  }

  // Stop ROS callbacks before dismantling the objects they access.
  if (graph_manager_) {
    graph_manager_->stop();
  }
  if (connection_timer_) {
    connection_timer_->cancel();
    connection_timer_.reset();
  }
  // Close the session barrier before detaching the delegate so any
  // onDataTrackPublished waiter unblocks instead of hanging across teardown.
  if (connection_manager_) {
    connection_manager_->stop();
  }

  // The SDK stores a raw delegate pointer. Detach it before disconnecting so
  // teardown events cannot call back into a partially destroyed ROS Portal node.
  if (room_) {
    room_->setDelegate(nullptr);
  }

  // Let an in-flight data-track publication finish while the room is usable.
  // A callback captured just before setDelegate(nullptr) observes the shutdown
  // flag and returns without touching the topic forwarder.
  shutting_down_.store(true, std::memory_order_relaxed);

  // These components own RPC handlers rather than RoomDelegate callbacks.
  // Release them while the local participant is still available so they can
  // unregister cleanly.
  service_forwarder_.reset();
  diagnostic_state_.service_forwarder_active.store(false, std::memory_order_relaxed);
  {
    const std::lock_guard<std::mutex> room_components_lock(room_components_mutex_);
    stopRoomComponents();
  }

  // Disconnect before destroying delegate targets. Room::disconnect() removes
  // its listener only after in-flight callbacks complete.
  if (room_) {
    RCLCPP_INFO(this->get_logger(), "Disconnecting LiveKit room...");
    try {
      (void)(room_->disconnect());
    } catch (const std::exception& error) {
      RCLCPP_ERROR(this->get_logger(), "Failed to disconnect LiveKit room during shutdown: %s", error.what());
    } catch (...) {
      RCLCPP_ERROR(this->get_logger(), "Failed to disconnect LiveKit room during shutdown");
    }
  }

  topic_forwarder_.reset();
  diagnostic_state_.topic_forwarder_active.store(false, std::memory_order_relaxed);
  graph_manager_.reset();
  connection_manager_.reset();
  diagnostic_state_.connection_manager_active.store(false, std::memory_order_relaxed);
  build_info_diagnostics_.reset();

  // Reset diagnostics_updater_ after all its task owners are gone.
  initialized_.store(false, std::memory_order_relaxed);
  diagnostics_updater_.reset();
  room_.reset();
  // livekit_runtime_ releases an owned SDK after all other members are gone.
}

diagnostics::DiagnosticsManagerFns RosPortal::makeDiagnosticsFns() {
  // Components are owned by this node and destroyed before it, so capturing
  // `this` is safe for the lifetime of every wrapper handed out here.
  diagnostics::DiagnosticsManagerFns fns;
  fns.add = [this](const std::string& name, const diagnostics::DiagnosticsManagerFns::TaskCallback& callback) {
    if (diagnostics_updater_ == nullptr) {
      RCLCPP_FATAL(this->get_logger(), "Cannot register diagnostic task '%s': diagnostics updater does not exist",
                   name.c_str());
      return;
    }
    diagnostics_updater_->removeByName(name);
    diagnostics_updater_->add(name, callback);
  };
  fns.remove = [this](const std::string& name) {
    if (diagnostics_updater_ == nullptr) {
      RCLCPP_FATAL(this->get_logger(), "Cannot deregister diagnostic task '%s': diagnostics updater does not exist",
                   name.c_str());
      return;
    }
    diagnostics_updater_->removeByName(name);
  };
  return fns;
}

bool RosPortal::startRoomComponents() {
  if (room_components_started_) {
    return true;
  }

  if (!prepareRoomSession()) {
    stopRoomComponents();
    return false;
  }
  if (!topic_forwarder_ && !initializeTopicForwarder(topics_)) {
    stopRoomComponents();
    return false;
  }
  if (!initializeCliManager()) {
    stopRoomComponents();
    return false;
  }
  if (!initializeLatchedTopicForwarder(topics_)) {
    stopRoomComponents();
    return false;
  }
  // Video sources publish through the local participant, so they are created
  // with the room session. A failure is isolated to its own source and must not
  // tear down topic or service forwarding.
  if (!initializeVideoSources(video_sources_)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize video source manager");
  }

  room_components_started_ = true;
  return true;
}

void RosPortal::stopRoomComponents() {
  // Reset before room_ so RPC handlers and workers can release room state.
  video_source_manager_.reset();
  cli_manager_.reset();
  diagnostic_state_.cli_manager_active.store(false, std::memory_order_relaxed);
  latched_topic_forwarder_.reset();
  {
    const std::lock_guard<std::mutex> lock(diagnostic_state_.metadata_mutex);
    if (diagnostic_state_.latched_topic_forwarder_active.has_value()) {
      diagnostic_state_.latched_topic_forwarder_active->store(false, std::memory_order_relaxed);
    }
  }
  topic_forwarder_.reset();
  diagnostic_state_.topic_forwarder_active.store(false, std::memory_order_relaxed);
  room_components_started_ = false;
  room_session_prepared_ = false;
}

bool RosPortal::prepareRoomSession() {
  if (room_session_prepared_) {
    return true;
  }

  if (!roomOperationsEnabled() || !room_) {
    return false;
  }

  const auto local_participant = room_->localParticipant().lock();
  if (!local_participant) {
    RCLCPP_ERROR(this->get_logger(), "Cannot prepare room session: local participant is unavailable");
    return false;
  }

  try {
    auto attributes = local_participant->attributes();
    attributes[kRobotParticipantAttribute] = "true";
    attributes[kLiveKitPortalRole] = kLiveKitPortalRoleValue;
    attributes[kRosPortalVersion] = ROS_PORTAL_VERSION;
    local_participant->setAttributes(attributes);
  } catch (const std::exception& error) {
    RCLCPP_ERROR(this->get_logger(), "Failed to set local participant attributes: %s", error.what());
    return false;
  } catch (...) {
    RCLCPP_ERROR(this->get_logger(), "Failed to set local participant attributes");
    return false;
  }

  {
    const std::lock_guard<std::mutex> lock(diagnostic_state_.metadata_mutex);
    diagnostic_state_.local_identity = local_participant->identity();
  }
  room_session_prepared_ = true;
  return true;
}

void RosPortal::processEndedRoomSession() {
  if (!room_session_ended_.exchange(false)) {
    return;
  }

  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  stopRoomComponents();
}

bool RosPortal::roomOperationsEnabled() const {
  return connection_manager_ ? connection_manager_->isOperationsEnabled() : room_operations_enabled_->load();
}

void RosPortal::listParticipants(ros_portal_msgs::srv::ListParticipants::Response& response) {
  const std::lock_guard<std::mutex> lock(shutdown_mutex_);
  response.success = false;
  response.err_msg = kRoomNotConnectedError;
  response.participants.clear();
  if (shutting_down_.load(std::memory_order_relaxed) || !room_ || !roomOperationsEnabled()) {
    return;
  }

  try {
    const auto local_participant = room_->localParticipant().lock();
    if (!local_participant) {
      response.err_msg = "local participant is unavailable";
      return;
    }
    const auto remote_participants = room_->remoteParticipants();
    std::vector<ros_portal_msgs::msg::Participant> participants;
    participants.reserve(remote_participants.size() + 1U);
    const auto add = [&participants](const livekit::Participant& participant) {
      ros_portal_msgs::msg::Participant entry;
      entry.name = participant.identity();
      const auto& attributes = participant.attributes();
      if (const auto it = attributes.find(kRosPortalVersion); it != attributes.end()) {
        entry.ros_portal_version = it->second;
      }
      participants.push_back(std::move(entry));
    };
    add(*local_participant);
    for (const auto& weak_participant : remote_participants) {
      if (const auto participant = weak_participant.lock()) {
        add(*participant);
      }
    }
    const auto by_name = [](const auto& a, const auto& b) { return a.name < b.name; };
    std::sort(participants.begin(), participants.end(), by_name);
    participants.erase(std::unique(participants.begin(), participants.end(),
                                   [](const auto& a, const auto& b) { return a.name == b.name; }),
                       participants.end());
    // Lifecycle events may disable operations while the SDK snapshot is collected.
    if (!roomOperationsEnabled()) {
      return;
    }
    response.participants = std::move(participants);
    response.err_msg.clear();
    response.success = true;
  } catch (const std::exception& error) {
    response.err_msg = std::string("failed to list participants: ") + error.what();
  } catch (...) {
    response.err_msg = "failed to list participants: unknown error";
  }
}

void RosPortal::pollConnection() {
  if (!initialized_.load(std::memory_order_relaxed)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "Polling connection while ROS Portal is not initialized, skipping...");
    return;
  }

  if (!connection_manager_) {
    RCLCPP_ERROR(this->get_logger(), "Room connection manager is not initialized");
    return;
  }

  processEndedRoomSession();

  if (!connection_manager_->isConnected()) {
    const std::lock_guard<std::mutex> lock(room_components_mutex_);
    if (!topic_forwarder_ && !initializeTopicForwarder(topics_)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize topic forwarder before room connection; retrying");
      return;
    }
  }

  if (!room_) {
    RCLCPP_ERROR(this->get_logger(), "LiveKit room is not initialized");
    return;
  }

  connection_manager_->poll(*room_);
  if (!connection_manager_->isConnected()) {
    return;
  }

  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  if (!startRoomComponents()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to start room-bound ROS Portal components; retrying");
  }
}

void RosPortal::initializeDiagnostics() {
  if (diagnostics_updater_ != nullptr) {
    return;
  }

  diagnostics_updater_ = std::make_unique<diagnostic_updater::Updater>(this);
  diagnostics_updater_->setHardwareID("ros_portal");
  diagnostics_updater_->add(kRosPortalStatusDiagnosticTaskName,
                            [this](diagnostic_updater::DiagnosticStatusWrapper& status) { populateStatus(status); });
}

void RosPortal::populateStatus(diagnostic_updater::DiagnosticStatusWrapper& status) {
  std::string config_path;
  std::string local_identity;
  bool latched_topic_forwarder_inactive = false;
  {
    const std::lock_guard<std::mutex> lock(diagnostic_state_.metadata_mutex);
    config_path = diagnostic_state_.config_path;
    local_identity = diagnostic_state_.local_identity;
    latched_topic_forwarder_inactive =
        diagnostic_state_.latched_topic_forwarder_active.has_value() &&
        !diagnostic_state_.latched_topic_forwarder_active->load(std::memory_order_relaxed);
  }

  std::string components_inactive;
  const auto append_component = [&components_inactive](const char* component) {
    if (!components_inactive.empty()) {
      components_inactive += ",";
    }
    components_inactive += component;
  };
  if (!diagnostic_state_.connection_manager_active.load(std::memory_order_relaxed)) {
    append_component("connection_manager");
  }
  if (!diagnostic_state_.topic_forwarder_active.load(std::memory_order_relaxed)) {
    append_component("topic_forwarder");
  }
  if (latched_topic_forwarder_inactive) {
    append_component("latched_topic_forwarder");
  }
  if (!diagnostic_state_.service_forwarder_active.load(std::memory_order_relaxed)) {
    append_component("service_forwarder");
  }
  if (!diagnostic_state_.cli_manager_active.load(std::memory_order_relaxed)) {
    append_component("cli_manager");
  }

  const bool has_inactive_components = !components_inactive.empty();

  const bool initialized = initialized_.load(std::memory_order_relaxed);
  const bool graph_discovery_active = diagnostic_state_.graph_discovery_active.load(std::memory_order_relaxed);

  status.add("initialized", initialized ? "true" : "false");
  status.add("components_inactive", has_inactive_components ? components_inactive : "none");
  status.add("config_path", config_path);
  status.add("graph_discovery_active", graph_discovery_active ? "true" : "false");
  status.add("local_identity", local_identity);

  if (!initialized) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "ROS Portal is not initialized");
  } else if (!graph_discovery_active) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                   "ROS Portal is initialized without an active graph discovery worker");
  } else if (has_inactive_components) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "ROS Portal has inactive components");
  } else {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "ROS Portal is initialized");
  }
}

bool RosPortal::reconcileGraphTopics(const TopicNamesAndTypes& topics) {
  processEndedRoomSession();
  if (!roomOperationsEnabled()) {
    return false;
  }

  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  if (!room_components_started_) {
    return false;
  }

  if (topic_forwarder_ && topic_forwarder_->needsGraphDiscovery()) {
    topic_forwarder_->reconcileTopics(topics);
  }
  if (latched_topic_forwarder_ && latched_topic_forwarder_->needsGraphDiscovery()) {
    latched_topic_forwarder_->reconcileTopics(topics);
  }
  return true;
}

void RosPortal::reapInactiveSubscriptions() {
  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  if (!room_components_started_) {
    return;
  }
  if (topic_forwarder_) {
    topic_forwarder_->reapExpiredSubscriptions();
  }
}

void RosPortal::onDataTrackPublished(livekit::Room&, const livekit::DataTrackPublishedEvent& event) {
  if (shutting_down_.load(std::memory_order_relaxed)) {
    return;
  }
  if (!event.track) {
    RCLCPP_ERROR(this->get_logger(), "Ignoring data track published event with null track pointer");
    return;
  }

  // Room::connect() can deliver already-published tracks before the connection
  // manager enables operations. Wait on that barrier so schema lookup runs only
  // after connect has finished enabling the session.
  if (!connection_manager_ || !connection_manager_->waitForOperations()) {
    RCLCPP_DEBUG(this->get_logger(), "Dropping LiveKit data track '%s' because the room session became unavailable",
                 event.track->info().name.c_str());
    return;
  }

  // Shutdown could have started while waiting for operations, check again to be sure
  if (shutting_down_.load(std::memory_order_relaxed)) {
    return;
  }

  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  if (topic_forwarder_) {
    topic_forwarder_->onDataTrackPublished(event.track);
  }
}

void RosPortal::onDataTrackUnpublished(livekit::Room&, const livekit::DataTrackUnpublishedEvent& event) {
  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  if (topic_forwarder_) {
    topic_forwarder_->onDataTrackUnpublished(event.sid);
  }
}

void RosPortal::onTrackSubscribed(livekit::Room&, const livekit::TrackSubscribedEvent& event) {
  if (shutting_down_.load(std::memory_order_relaxed) || !event.track) {
    return;
  }
  // The room auto-subscribes to every media track, and the SDK decodes each
  // subscribed track even when nothing reads it. Unsubscribe from what ROS
  // Portal does not republish. This covers tracks present at join time.
  const bool audio = event.track->kind() == livekit::TrackKind::KIND_AUDIO;
  if (!audio && event.track->kind() != livekit::TrackKind::KIND_VIDEO) {
    unsubscribeUnusedTrack(event);
    return;
  }
  if (!event.participant) {
    RCLCPP_ERROR(this->get_logger(), "Ignoring media track '%s' subscribed without a participant",
                 event.track->name().c_str());
    return;
  }

  // Same barrier as onDataTrackPublished(): connect can deliver tracks before
  // the connection manager enables room operations.
  if (!connection_manager_ || !connection_manager_->waitForOperations()) {
    RCLCPP_DEBUG(this->get_logger(), "Dropping LiveKit media track '%s' because the room session became unavailable",
                 event.track->name().c_str());
    return;
  }
  if (shutting_down_.load(std::memory_order_relaxed)) {
    return;
  }

  if (audio && agent_session_) {
    const auto track_topic = utils::normalizeTrackTopicName(event.track->name());
    if (track_topic && !agent_session_->acceptsAudioTrack(*track_topic, event.participant->identity())) {
      RCLCPP_INFO(this->get_logger(),
                  "Ignoring agent audio track '%s' from '%s' because that participant is not the dispatched agent",
                  event.track->name().c_str(), event.participant->identity().c_str());
      unsubscribeUnusedTrack(event);
      return;
    }
  }

  bool republished = false;
  {
    const std::lock_guard<std::mutex> lock(room_components_mutex_);
    if (topic_forwarder_) {
      republished =
          audio
              ? topic_forwarder_->onAudioTrackSubscribed(event.track, event.participant->identity(), event.publication)
              : topic_forwarder_->onVideoTrackSubscribed(event.track, event.participant->identity(), event.publication);
    }
  }
  if (!republished) {
    unsubscribeUnusedTrack(event);
  }
}

void RosPortal::unsubscribeUnusedTrack(const livekit::TrackSubscribedEvent& event) {
  if (!event.publication) {
    return;
  }
  try {
    event.publication->setSubscribed(false);
    RCLCPP_DEBUG(this->get_logger(), "Unsubscribed from unused LiveKit track '%s'", event.track->name().c_str());
  } catch (const std::exception& error) {
    RCLCPP_WARN(this->get_logger(), "Failed to unsubscribe from unused LiveKit track '%s': %s",
                event.track->name().c_str(), error.what());
  }
}

void RosPortal::onTrackUnsubscribed(livekit::Room&, const livekit::TrackUnsubscribedEvent& event) {
  if (!event.track) {
    return;
  }
  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  if (topic_forwarder_) {
    if (event.track->kind() == livekit::TrackKind::KIND_AUDIO) {
      topic_forwarder_->onAudioTrackUnsubscribed(event.track->sid());
    } else if (event.track->kind() == livekit::TrackKind::KIND_VIDEO) {
      topic_forwarder_->onVideoTrackUnsubscribed(event.track->sid());
    }
  }
}

void RosPortal::onParticipantConnected(livekit::Room& room, const livekit::ParticipantConnectedEvent& event) {
  if (agent_session_ && event.participant && event.participant->kind() == livekit::ParticipantKind::Agent) {
    agent_session_->onAgentJoined(event.participant->identity());
  }
  if (connection_manager_) {
    connection_manager_->onParticipantConnected(room, event);
  }
}

void RosPortal::onParticipantDisconnected(livekit::Room& room, const livekit::ParticipantDisconnectedEvent& event) {
  if (agent_session_ && event.participant && event.participant->kind() == livekit::ParticipantKind::Agent) {
    setAudioGate(agent_session_->onAgentLeft(event.participant->identity()), false);
  }
  if (connection_manager_) {
    connection_manager_->onParticipantDisconnected(room, event);
  }
}

void RosPortal::setAudioGate(const std::string& topic, bool open) {
  if (topic.empty()) {
    return;
  }
  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  if (topic_forwarder_) {
    topic_forwarder_->setAudioGateOpen(topic, open);
  }
}

void RosPortal::onWakeword(std::size_t agent) {
  const auto& config = agent_session_->agents()[agent];
  std::string room_name;
  std::string robot_identity;
  {
    const std::lock_guard<std::mutex> lock(shutdown_mutex_);
    if (shutting_down_.load(std::memory_order_relaxed) || !room_ || !roomOperationsEnabled()) {
      RCLCPP_WARN(this->get_logger(), "Ignoring wake word for agent '%s' because the room is not connected",
                  config.name.c_str());
      return;
    }
    const auto decision = agent_session_->onWakeword(agent, roomHasAgent(*room_), std::chrono::steady_clock::now());
    if (!decision.dispatch) {
      RCLCPP_INFO(this->get_logger(), "Ignoring wake word for agent '%s' because agent '%s' is already running",
                  config.name.c_str(),
                  decision.running_agent.empty() ? "<not dispatched by ROS Portal>" : decision.running_agent.c_str());
      return;
    }
    setAudioGate(decision.close_gate, false);
    setAudioGate(config.ros_audio_topic.value_or(std::string{}), true);
    room_name = room_->roomInfo().name;
    // The agent reads the robot from this identity, in the room it is dispatched to.
    if (const auto participant = room_->localParticipant().lock()) {
      robot_identity = participant->identity();
    }
  }

  RCLCPP_INFO(this->get_logger(), "Wake word detected; dispatching agent '%s' to room '%s'", config.name.c_str(),
              room_name.c_str());
  // A fresh token does not expire between wake words. The token fetch and the
  // request timeout bound this wait, and the reentrant callback group keeps other callbacks running.
  const auto credentials = agent_token_loader_ ? agent_token_loader_->load() : std::nullopt;
  if (credentials) {
    const auto result = utils::postAgentDispatch(config.dispatch_url, credentials->participant_token,
                                                 utils::agentDispatchBody(room_name, robot_identity));
    if (result.ok) {
      RCLCPP_INFO(this->get_logger(), "Created dispatch '%s' for agent '%s'", result.dispatch_id.c_str(),
                  config.name.c_str());
      return;
    }
    RCLCPP_ERROR(this->get_logger(), "Failed to dispatch agent '%s' through '%s': HTTP %ld %s", config.name.c_str(),
                 config.dispatch_url.c_str(), result.status, result.error.c_str());
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to load a token for the dispatch of agent '%s'", config.name.c_str());
  }
  const auto gate = agent_session_->onDispatchFailed(agent);
  const std::lock_guard<std::mutex> lock(shutdown_mutex_);
  if (!shutting_down_.load(std::memory_order_relaxed)) {
    setAudioGate(gate, false);
  }
}

void RosPortal::onConnectionStateChanged(livekit::Room& room, const livekit::ConnectionStateChangedEvent& event) {
  if (connection_manager_) {
    connection_manager_->onConnectionStateChanged(room, event);
  }
}

void RosPortal::onDisconnected(livekit::Room& room, const livekit::DisconnectedEvent& event) {
  if (connection_manager_) {
    connection_manager_->onDisconnected(room, event);
  }
}

void RosPortal::onRoomEos(livekit::Room&, const livekit::RoomEosEvent&) {
  room_session_ended_.store(true);
  if (connection_manager_) {
    connection_manager_->onRoomEos();
  }
}

void RosPortal::onReconnecting(livekit::Room& room, const livekit::ReconnectingEvent& event) {
  if (connection_manager_) {
    connection_manager_->onReconnecting(room, event);
  }
  const std::lock_guard<std::mutex> lock(room_components_mutex_);
  if (topic_forwarder_) {
    topic_forwarder_->discardOutboundAudio();
  }
}

void RosPortal::onReconnected(livekit::Room& room, const livekit::ReconnectedEvent& event) {
  if (connection_manager_) {
    connection_manager_->onReconnected(room, event);
  }
}

void RosPortal::onRoomUpdated(livekit::Room& room, const livekit::RoomUpdatedEvent& event) {
  if (connection_manager_) {
    connection_manager_->onRoomUpdated(room, event);
  }
}

void RosPortal::onParticipantsUpdated(livekit::Room& room, const livekit::ParticipantsUpdatedEvent& event) {
  if (connection_manager_) {
    connection_manager_->onParticipantsUpdated(room, event);
  }
}

/// Helpers

bool RosPortal::initializeTopicForwarder(const std::vector<ros_portal_config::TopicConfig>& topics) {
  try {
    const auto best_effort_qos_topics = this->get_parameter("best_effort_qos_topics").as_string_array();
    auto forwarder_options = utils::topicForwarderOptions(topics, enable_all_ros_topic_stats_, min_qos_depth_,
                                                          max_qos_depth_, best_effort_qos_topics, this->get_logger());
    if (agent_session_) {
      forwarder_options.gated_audio_topics = utils::gatedAudioTopics(agent_session_->agents());
    }
    forwarder_options.topic_snapshot = [manager = graph_manager_.get()]() { return manager->topics(); };

    TopicForwarder::LiveKitMethods forwarder_lk_methods;
    forwarder_lk_methods.is_room_available = [operations_enabled = room_operations_enabled_]() {
      return operations_enabled->load();
    };
    forwarder_lk_methods.publish_data_track = [this](const std::string& topic_name,
                                                     const livekit::DataTrackSchemaId& schema_id)
        -> livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string> {
      if (!roomOperationsEnabled()) {
        return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::failure(
            "room connection is unavailable");
      }
      const auto participant = room_ ? room_->localParticipant().lock() : nullptr;
      if (!participant) {
        return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::failure(
            "local participant is unavailable");
      }

      livekit::DataTrackPublishOptions options;
      options.name = topic_name;
      options.schema = schema_id;
      // The schema encoding dictates the wire format: a JsonSchema schema
      // describes self-describing JSON frames; every other supported schema
      // (Ros2Msg, Ros2Idl) describes raw ROS CDR frames.
      options.frame_encoding = schema_id.encoding == livekit::DataTrackSchemaEncoding::JsonSchema
                                   ? livekit::DataTrackFrameEncoding::Json
                                   : livekit::DataTrackFrameEncoding::Cdr;
      const auto publish_result = participant->publishDataTrack(options);
      if (!publish_result) {
        const auto& error = publish_result.error();
        return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::failure(
            "code=" + std::to_string(static_cast<std::uint32_t>(error.code)) + " message=" + error.message);
      }

      auto track = publish_result.value();
      if (!track) {
        return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::failure(
            "publishDataTrack returned null track");
      }

      auto writer = std::make_shared<TopicForwarder::DataTrackWriter>();
      writer->try_push = [operations_enabled = room_operations_enabled_, track = std::move(track)](
                             const std::uint8_t* data, std::size_t size) {
        if (!operations_enabled->load()) {
          return livekit::Result<void, std::string>::success();
        }
        const auto push_result = track->tryPush(data, size);
        if (!push_result) {
          const auto& error = push_result.error();
          return livekit::Result<void, std::string>::failure(
              "code=" + std::to_string(static_cast<std::uint32_t>(error.code)) + " message=" + error.message);
        }
        return livekit::Result<void, std::string>::success();
      };
      return livekit::Result<std::shared_ptr<TopicForwarder::DataTrackWriter>, std::string>::success(std::move(writer));
    };

    forwarder_lk_methods.schema.define_schema = [this](const livekit::DataTrackSchemaId& schema_id,
                                                       const std::string& schema_text) {
      if (!roomOperationsEnabled()) {
        return false;
      }
      const auto participant = room_ ? room_->localParticipant().lock() : nullptr;
      if (!participant) {
        return false;
      }
      return participant->defineSchema(schema_id, schema_text);
    };

    forwarder_lk_methods.schema.get_schema =
        [this](const livekit::DataTrackSchemaId& schema_id,
               const std::string& participant_identity) -> std::optional<std::string> {
      if (!roomOperationsEnabled()) {
        return std::nullopt;
      }
      const auto participant = room_ ? room_->localParticipant().lock() : nullptr;
      if (!participant) {
        return std::nullopt;
      }
      return participant->getSchema(schema_id, participant_identity);
    };

    forwarder_lk_methods.publish_audio_track = [this](const std::string& topic_name, int rate,
                                                      int channels) -> TopicForwarder::AudioTrackSink {
      const auto participant = roomOperationsEnabled() && room_ ? room_->localParticipant().lock() : nullptr;
      if (!participant) {
        return {};
      }
      auto source = std::make_shared<livekit::AudioSource>(rate, channels);
      auto track = livekit::LocalAudioTrack::createLocalAudioTrack(topic_name, source);
      if (!track) {
        throw std::runtime_error("createLocalAudioTrack returned a null track");
      }
      TopicForwarder::AudioTrackSink sink{
          [source](const livekit::AudioFrame& frame) { source->captureFrame(frame); },
          [participant, track] {
            if (const auto publication = track->publication()) {
              participant->unpublishTrack(publication->sid());
            }
          },
          [track](bool muted) { muted ? track->mute() : track->unmute(); },
      };
      livekit::TrackPublishOptions publish_options;
      publish_options.source = livekit::TrackSource::SOURCE_MICROPHONE;
      participant->publishTrack(track, publish_options);
      return sink;
    };

    forwarder_lk_methods.publish_video_track =
        [this](const std::string& topic_name, int width,
               int height) -> livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string> {
      if (!roomOperationsEnabled()) {
        return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::failure(
            "room connection is unavailable");
      }
      const auto participant = room_ ? room_->localParticipant().lock() : nullptr;
      if (!participant) {
        return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::failure(
            "local participant is unavailable");
      }

      try {
        auto source = std::make_shared<livekit::VideoSource>(width, height);
        auto track = livekit::LocalVideoTrack::createLocalVideoTrack(topic_name, source);
        if (!track) {
          return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::failure(
              "createLocalVideoTrack returned null track");
        }
        // Receivers restore the ROS header from this metadata, so inbound
        // CompressedImage stamps stay on the sender's clock (see
        // docs/configuration.md "Inbound video").
        livekit::TrackPublishOptions publish_options;
        publish_options.source = livekit::TrackSource::SOURCE_CAMERA;
        publish_options.frame_metadata_features = livekit::FrameMetadataFeatures{};
        publish_options.frame_metadata_features->user_timestamp = true;
        publish_options.frame_metadata_features->user_data = true;
        participant->publishTrack(track, publish_options);

        auto sink = std::make_shared<TopicForwarder::VideoTrackSink>();
        sink->width = width;
        sink->height = height;
        // The forwarder calls capture_frame under the topic's lock, so the
        // reused capture options and cached frame_id need no extra locking.
        livekit::VideoCaptureOptions capture_options;
        capture_options.metadata.emplace();
        sink->capture_frame =
            [operations_enabled = room_operations_enabled_, source = std::move(source), track = std::move(track),
             capture_options = std::move(capture_options), last_frame_id = std::optional<std::string>{}](
                const livekit::VideoFrame& frame, const TopicForwarder::VideoFrameStamp& stamp) mutable {
              if (!operations_enabled->load()) {
                return;
              }
              (void)track;
              auto& metadata = *capture_options.metadata;
              capture_options.timestamp_us = stamp.timestamp_us;
              metadata.user_timestamp_us =
                  stamp.timestamp_us >= 0 ? std::optional<std::uint64_t>(static_cast<std::uint64_t>(stamp.timestamp_us))
                                          : std::nullopt;
              // Encode the frame_id only when it changes, so steady frames do not allocate.
              if (stamp.frame_id != last_frame_id) {
                last_frame_id = stamp.frame_id ? std::optional<std::string>(*stamp.frame_id) : std::nullopt;
                metadata.user_data = stamp.frame_id ? utils::encodeFrameIdUserData(*stamp.frame_id) : std::nullopt;
              }
              source->captureFrame(frame, capture_options);
            };
        return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::success(std::move(sink));
      } catch (const std::exception& error) {
        return livekit::Result<std::shared_ptr<TopicForwarder::VideoTrackSink>, std::string>::failure(error.what());
      }
    };

    topic_forwarder_ = std::make_unique<TopicForwarder>(
        std::move(forwarder_options),
        TopicForwarder::NodeInterfaces{get_node_base_interface(), get_node_clock_interface(),
                                       get_node_logging_interface(), get_node_parameters_interface(),
                                       get_node_timers_interface(), get_node_topics_interface(),
                                       get_node_graph_interface()},
        std::move(forwarder_lk_methods), makeDiagnosticsFns());
    diagnostic_state_.topic_forwarder_active.store(topic_forwarder_ != nullptr, std::memory_order_relaxed);
  } catch (...) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize topic forwarder, unknown exception");
    return false;
  }
  return topic_forwarder_ != nullptr;
}

bool RosPortal::initializeVideoSources(const std::vector<ros_portal_config::VideoSourceConfig>& video_sources) {
  VideoSourceManager::LiveKitMethods methods;
  methods.create_and_publish = [this](const ros_portal_config::VideoSourceConfig& config)
      -> livekit::Result<std::shared_ptr<VideoSourceManager::Session>, std::string> {
    const auto participant = room_ ? room_->localParticipant().lock() : nullptr;
    if (!participant) {
      return livekit::Result<std::shared_ptr<VideoSourceManager::Session>, std::string>::failure(
          "local participant is unavailable");
    }

    try {
      auto created = capture::createCaptureSource(config.source).get();
      if (!created) {
        return livekit::Result<std::shared_ptr<VideoSourceManager::Session>, std::string>::failure(
            created.error().message);
      }
      auto capture_source = std::move(created).value();
      if (!capture_source || !capture_source->videoSource()) {
        return livekit::Result<std::shared_ptr<VideoSourceManager::Session>, std::string>::failure(
            "capture source creation returned no video source");
      }

      // GStreamer sources discover resolution from negotiated pipeline caps, so
      // log what the SDK settled on.
      RCLCPP_INFO(this->get_logger(), "Capture source '%s' (%s) negotiated %dx%d", config.track_name.c_str(),
                  ros_portal_config::toString(config.source.type), capture_source->width(), capture_source->height());

      auto track = livekit::LocalVideoTrack::createLocalVideoTrack(config.track_name, capture_source->videoSource());
      if (!track) {
        return livekit::Result<std::shared_ptr<VideoSourceManager::Session>, std::string>::failure(
            "failed to create local video track");
      }

      participant->publishTrack(track, capture_source->publishOptions(
                                           capture::capturePublishOptions(config.publish_options, config.simulcast)));

      auto session = std::make_shared<VideoSourceManager::Session>();
      auto pending = std::make_shared<capture::CaptureCompletion>();
      session->start = [capture_source, pending] {
        const auto started = capture_source->start();
        if (!started) {
          throw std::runtime_error(started.error().message);
        }
        pending->setResult(capture_source->join());
      };
      session->stop = [capture_source, pending] {
        const auto stopped = capture_source->stop();
        if (!stopped) {
          throw std::runtime_error(stopped.error().message);
        }
        pending->wait(std::chrono::seconds(5));
      };
      session->poll_result = [pending]() -> std::optional<VideoSourceResult> {
        auto finished = pending->poll();
        if (!finished) {
          return std::nullopt;
        }
        const auto& result = *finished;
        VideoSourceResult mapped;
        if (!result) {
          mapped.error = result.error().message;
        } else {
          mapped.frames_captured = result.value().frames_captured;
          mapped.exit = result.value().exit == livekit::capture::CaptureExit::EndOfStream ? VideoSourceExit::EndOfStream
                                                                                          : VideoSourceExit::Stopped;
        }
        return mapped;
      };
      session->unpublish = [participant, track] {
        if (const auto publication = track->publication()) {
          participant->unpublishTrack(publication->sid());
        }
      };
      return livekit::Result<std::shared_ptr<VideoSourceManager::Session>, std::string>::success(std::move(session));
    } catch (const std::exception& error) {
      return livekit::Result<std::shared_ptr<VideoSourceManager::Session>, std::string>::failure(error.what());
    }
  };

  try {
    video_source_manager_ = std::make_unique<VideoSourceManager>(video_sources, std::move(methods),
                                                                 makeDiagnosticsFns(), this->get_logger());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(this->get_logger(), "Failed to construct video source manager: %s", error.what());
    return false;
  }
  return true;
}

bool RosPortal::initializeCliManager() {
  try {
    cli::Manager::LiveKitMethods cli_lk_methods{
        [operations_enabled = room_operations_enabled_]() { return operations_enabled->load(); },
        [this](const std::string& id) { return hasParticipant(id); },
        [this](const std::string& id, const std::string& method, const std::string& payload, std::uint8_t timeout_sec) {
          return rpcPerform(id, method, payload, timeout_sec);
        },
        [this](const std::string& method, RpcHandler handler) { return rpcRegisterMethod(method, std::move(handler)); },
        [this](const std::string& method) { return rpcUnregisterMethod(method); },
    };
    const auto topic_publish_allowed = [this](const std::string& topic_name) {
      return topic_forwarder_ && topic_forwarder_->isIncomingTopicAllowed(topic_name);
    };
    cli::Manager::NodeInterfaces node_interfaces{
        this->get_node_base_interface(),
        this->get_node_services_interface(),
        this->get_node_graph_interface(),
        this->get_node_topics_interface(),
        this->get_node_logging_interface(),
        [graph = this->get_node_graph_interface()]() {
          return std::make_shared<const TopicNamesAndTypes>(graph->get_topic_names_and_types());
        },
        [manager = graph_manager_.get()]() { return manager->services(); },
    };
    cli_manager_ =
        std::make_unique<cli::Manager>(std::move(node_interfaces), reentrant_callback_group_, std::move(cli_lk_methods),
                                       std::move(topic_publish_allowed), makeDiagnosticsFns());
    diagnostic_state_.cli_manager_active.store(cli_manager_ != nullptr, std::memory_order_relaxed);
  } catch (...) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize ROS2 CLI manager, unknown exception");
    return false;
  }

  return cli_manager_ != nullptr;
}

bool RosPortal::initializeServiceForwarder(const std::vector<ros_portal_config::ServiceConfig>& services) {
  try {
    const ServiceForwarder::LiveKitMethods livekit_methods{
        [operations_enabled = room_operations_enabled_]() { return operations_enabled->load(); },
        [this](const std::string& id) { return hasParticipant(id); },
        [this](const std::string& id, const std::string& method, const std::string& payload, std::uint8_t timeout_sec) {
          return rpcPerform(id, method, payload, timeout_sec);
        },
    };
    service_forwarder_ = std::make_unique<ServiceForwarder>(
        utils::outgoingServiceRoutes(services),
        ServiceForwarder::NodeInterfaces{get_node_base_interface(), get_node_services_interface(),
                                         get_node_logging_interface()},
        reentrant_callback_group_, livekit_methods, makeDiagnosticsFns());
    diagnostic_state_.service_forwarder_active.store(service_forwarder_ != nullptr, std::memory_order_relaxed);
  } catch (const std::exception& error) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize service forwarder: %s", error.what());
    return false;
  } catch (...) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize service forwarder, unknown exception");
    return false;
  }

  return service_forwarder_ != nullptr;
}

bool RosPortal::initializeLatchedTopicForwarder(const std::vector<ros_portal_config::TopicConfig>& topics) {
  auto options = utils::latchedTopicForwarderOptions(topics, enable_all_ros_topic_stats_);
  const bool latched_topics_configured = !options.outbound_topics.empty() || !options.inbound_topics.empty();
  if (!latched_topics_configured) {
    {
      const std::lock_guard<std::mutex> lock(diagnostic_state_.metadata_mutex);
      diagnostic_state_.latched_topic_forwarder_active.reset();
    }
    RCLCPP_INFO(this->get_logger(), "No latched topics configured; skipping latched topic forwarder");
    return true;
  }

  try {
    LatchedTopicForwarder::LiveKitMethods methods;
    methods.is_room_available = [operations_enabled = room_operations_enabled_]() {
      return operations_enabled->load();
    };
    methods.register_rpc_method = [this](const std::string& method, RpcHandler handler) {
      return rpcRegisterMethod(method, std::move(handler));
    };
    methods.unregister_rpc_method = [this](const std::string& method) { return rpcUnregisterMethod(method); };
    methods.perform_rpc = [this](const std::string& id, const std::string& method, const std::string& payload,
                                 std::uint8_t timeout_sec) { return rpcPerform(id, method, payload, timeout_sec); };
    methods.list_remote_identities = [this]() {
      std::vector<std::string> identities;
      if (!roomOperationsEnabled() || !room_) {
        return identities;
      }
      for (const auto& weak_participant : room_->remoteParticipants()) {
        if (const auto participant = weak_participant.lock()) {
          identities.push_back(participant->identity());
        }
      }
      return identities;
    };

    latched_topic_forwarder_ = std::make_unique<LatchedTopicForwarder>(
        std::move(options),
        LatchedTopicForwarder::NodeInterfaces{get_node_base_interface(), get_node_clock_interface(),
                                              get_node_logging_interface(), get_node_parameters_interface(),
                                              get_node_timers_interface(), get_node_topics_interface()},
        std::move(methods), makeDiagnosticsFns());
    latched_topic_forwarder_->start();
    {
      const std::lock_guard<std::mutex> lock(diagnostic_state_.metadata_mutex);
      if (diagnostic_state_.latched_topic_forwarder_active.has_value()) {
        diagnostic_state_.latched_topic_forwarder_active->store(latched_topic_forwarder_ != nullptr,
                                                                std::memory_order_relaxed);
      } else {
        diagnostic_state_.latched_topic_forwarder_active.emplace(latched_topic_forwarder_ != nullptr);
      }
    }
  } catch (const std::exception& error) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize latched topic forwarder: %s", error.what());
    return false;
  } catch (...) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize latched topic forwarder, unknown exception");
    return false;
  }

  return latched_topic_forwarder_ != nullptr;
}

bool RosPortal::hasParticipant(const std::string& participant_id) const {
  if (!roomOperationsEnabled()) {
    return false;
  }
  if (!room_) {
    RCLCPP_ERROR(this->get_logger(), "Room is not available, cannot check for participant '%s'",
                 participant_id.c_str());
    return false;
  }
  return static_cast<bool>(room_->remoteParticipant(participant_id).lock());
}

std::optional<std::string> RosPortal::rpcPerform(const std::string& participant_id, const std::string& method,
                                                 const std::string& payload, std::uint8_t timeout_sec) {
  if (!roomOperationsEnabled()) {
    return std::nullopt;
  }
  const auto local_participant = room_ ? room_->localParticipant().lock() : nullptr;
  if (!local_participant) {
    RCLCPP_ERROR(this->get_logger(),
                 "LiveKit RPC '%s' to participant '%s' failed: local participant "
                 "is unavailable",
                 method.c_str(), participant_id.c_str());
    return std::nullopt;
  }

  try {
    return local_participant->performRpc(participant_id, method, payload, static_cast<double>(timeout_sec));
  } catch (const livekit::RpcError& error) {
    RCLCPP_ERROR(this->get_logger(), "LiveKit RPC '%s' to participant '%s' failed: code=%u message=%s", method.c_str(),
                 participant_id.c_str(), error.code(), error.message().c_str());
    return std::nullopt;
  }
}

bool RosPortal::rpcRegisterMethod(const std::string& method, RpcHandler handler) {
  if (!roomOperationsEnabled()) {
    return false;
  }
  const auto local_participant = room_ ? room_->localParticipant().lock() : nullptr;
  if (!local_participant) {
    RCLCPP_WARN(this->get_logger(),
                "Cannot register RPC method '%s': LiveKit local participant is "
                "unavailable",
                method.c_str());
    return false;
  }

  try {
    local_participant->registerRpcMethod(method,
                                         [operations_enabled = room_operations_enabled_, handler = std::move(handler)](
                                             const livekit::RpcInvocationData& data) -> std::optional<std::string> {
                                           if (!operations_enabled->load()) {
                                             return std::nullopt;
                                           }
                                           return handler(data.payload);
                                         });
  } catch (const livekit::RpcError& error) {
    RCLCPP_ERROR(this->get_logger(), "LiveKit RPC method '%s' registration failed: code=%u message=%s", method.c_str(),
                 error.code(), error.message().c_str());
    return false;
  }
  return true;
}

bool RosPortal::rpcUnregisterMethod(const std::string& method) {
  const auto local_participant = room_ ? room_->localParticipant().lock() : nullptr;
  if (!local_participant) {
    if (!roomOperationsEnabled()) {
      RCLCPP_DEBUG(this->get_logger(),
                   "Skipping RPC method '%s' unregistration: room session has already released its local participant",
                   method.c_str());
      return true;
    }
    RCLCPP_WARN(this->get_logger(),
                "Cannot unregister RPC method '%s': LiveKit local participant "
                "is unavailable",
                method.c_str());
    return false;
  }

  try {
    local_participant->unregisterRpcMethod(method);
  } catch (const livekit::RpcError& error) {
    if (!roomOperationsEnabled()) {
      RCLCPP_DEBUG(this->get_logger(), "RPC method '%s' was released with the ended room session: code=%u message=%s",
                   method.c_str(), error.code(), error.message().c_str());
      return true;
    }
    RCLCPP_ERROR(this->get_logger(), "LiveKit RPC method '%s' unregistration failed: code=%u message=%s",
                 method.c_str(), error.code(), error.message().c_str());
    return false;
  } catch (const std::exception& error) {
    // A terminal disconnect can invalidate the participant handle between the
    // weak-pointer promotion above and this call. LocalParticipant::shutdown()
    // already clears every RPC handler in that case.
    if (!roomOperationsEnabled()) {
      RCLCPP_DEBUG(this->get_logger(), "RPC method '%s' was released with the ended room session: %s", method.c_str(),
                   error.what());
      return true;
    }
    RCLCPP_ERROR(this->get_logger(), "LiveKit RPC method '%s' unregistration failed: %s", method.c_str(), error.what());
    return false;
  } catch (...) {
    if (!roomOperationsEnabled()) {
      RCLCPP_DEBUG(this->get_logger(), "RPC method '%s' was released with the ended room session", method.c_str());
      return true;
    }
    RCLCPP_ERROR(this->get_logger(), "LiveKit RPC method '%s' unregistration failed", method.c_str());
    return false;
  }
  return true;
}

} // namespace ros_portal

RCLCPP_COMPONENTS_REGISTER_NODE(ros_portal::RosPortal)
