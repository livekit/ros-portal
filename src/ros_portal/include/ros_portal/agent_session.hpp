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

#include <chrono>
#include <cstddef>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "ros_portal_config/config/config_parser.hpp"

namespace ros_portal {

/// @brief Tracks the one configured agent that is dispatched or in the room.
///
/// Only one agent runs at a time. A wake word starts a dispatch only when no
/// agent is in the room and no earlier dispatch is waiting for its agent. The
/// first agent participant that joins after a dispatch is taken as that agent.
/// Thread-safe; independent of ROS and LiveKit.
class AgentSession {
public:
  using Clock = std::chrono::steady_clock;

  /// @brief Outcome of a wake word.
  struct WakewordDecision {
    /// @brief True when the caller must dispatch the agent and open its gate.
    bool dispatch = false;
    /// @brief When `dispatch` is false: name of the agent that runs, or empty for an agent ROS Portal did not dispatch.
    std::string running_agent;
    /// @brief Gated topic of an expired dispatch that the caller must close, or empty.
    std::string close_gate;
  };

  /// @param agents Configured agents, indexed by position in later calls.
  /// @param join_timeout Time a dispatch waits for its agent before a wake word can dispatch again.
  explicit AgentSession(std::vector<ros_portal_config::AgentConfig> agents,
                        std::chrono::nanoseconds join_timeout = std::chrono::seconds(15));

  /// @brief Return the configured agents.
  const std::vector<ros_portal_config::AgentConfig>& agents() const { return agents_; }

  /// @brief Decide what a wake word of agent @p agent does, and record a new dispatch.
  /// @param agent Index into agents().
  /// @param room_has_agent True when any agent participant is in the room.
  /// @param now Current steady-clock time.
  WakewordDecision onWakeword(std::size_t agent, bool room_has_agent, Clock::time_point now);

  /// @brief Record @p identity as the dispatched agent when a dispatch waits for its agent.
  void onAgentJoined(const std::string& identity);

  /// @brief End the session of the agent @p identity.
  /// @return The gated topic to close, or empty when @p identity is not the running agent or has no gated topic.
  std::string onAgentLeft(const std::string& identity);

  /// @brief End a dispatch of @p agent whose request failed before its agent joined.
  /// @return The gated topic to close, or empty.
  std::string onDispatchFailed(std::size_t agent);

  /// @brief Return whether ROS Portal may republish audio track @p track_topic from @p identity.
  ///
  /// A track that no agent names as `agent_audio_track` is always accepted.
  /// An agent track is accepted only from the running agent, and only when it names that track.
  /// @param track_topic Normalized track name, for example `/agent/speech`.
  /// @param identity Identity of the publishing participant.
  bool acceptsAudioTrack(const std::string& track_topic, const std::string& identity) const;

private:
  /// @brief Return the gated topic of @p agent, or empty.
  std::string gateOf(std::size_t agent) const;
  /// @brief Clear the running agent. Requires mutex_.
  std::string endLocked();

  const std::vector<ros_portal_config::AgentConfig> agents_;
  const std::chrono::nanoseconds join_timeout_;
  mutable std::mutex mutex_;
  /// @brief Index of the dispatched or running agent.
  std::optional<std::size_t> active_;
  /// @brief Identity of the running agent; empty while its dispatch waits.
  std::string active_identity_;
  /// @brief Time of the dispatch of the active agent.
  Clock::time_point dispatched_at_{};
};

} // namespace ros_portal
