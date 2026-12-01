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

#include "ros_portal/agent_session.hpp"

#include <utility>

namespace ros_portal {

AgentSession::AgentSession(std::vector<ros_portal_config::AgentConfig> agents, std::chrono::nanoseconds join_timeout)
    : agents_(std::move(agents)), join_timeout_(join_timeout) {}

AgentSession::WakewordDecision AgentSession::onWakeword(std::size_t agent, bool room_has_agent, Clock::time_point now) {
  const std::lock_guard<std::mutex> lock(mutex_);
  WakewordDecision decision;
  const bool waiting = active_ && active_identity_.empty() && now - dispatched_at_ < join_timeout_;
  if (room_has_agent || waiting) {
    // An agent that joined is in the room, so the active entry names it. Otherwise it is unknown.
    if (active_ && (waiting || !active_identity_.empty())) {
      decision.running_agent = agents_[*active_].name;
    }
    return decision;
  }
  // The active agent left without an event, for example across a full reconnect, or its join timed out.
  if (active_) {
    const auto stale_gate = endLocked();
    if (stale_gate != gateOf(agent)) {
      decision.close_gate = stale_gate;
    }
  }
  active_ = agent;
  dispatched_at_ = now;
  decision.dispatch = true;
  return decision;
}

void AgentSession::onAgentJoined(const std::string& identity) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (active_ && active_identity_.empty()) {
    active_identity_ = identity;
  }
}

std::string AgentSession::onAgentLeft(const std::string& identity) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!active_ || active_identity_.empty() || active_identity_ != identity) {
    return {};
  }
  return endLocked();
}

std::string AgentSession::onDispatchFailed(std::size_t agent) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (active_ != agent || !active_identity_.empty()) {
    return {};
  }
  return endLocked();
}

bool AgentSession::acceptsAudioTrack(const std::string& track_topic, const std::string& identity) const {
  bool agent_track = false;
  for (const auto& agent : agents_) {
    agent_track = agent_track || agent.agent_audio_track == track_topic;
  }
  if (!agent_track) {
    return true;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  return active_ && !active_identity_.empty() && identity == active_identity_ &&
         agents_[*active_].agent_audio_track == track_topic;
}

std::string AgentSession::gateOf(std::size_t agent) const {
  return agents_[agent].ros_audio_topic.value_or(std::string{});
}

std::string AgentSession::endLocked() {
  if (!active_) {
    return {};
  }
  auto gate = gateOf(*active_);
  active_.reset();
  active_identity_.clear();
  return gate;
}

} // namespace ros_portal
