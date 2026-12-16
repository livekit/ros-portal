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

#include <gtest/gtest.h>

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace ros_portal {
namespace {

using std::chrono::seconds;

ros_portal_config::AgentConfig makeAgent(const std::string& name, std::optional<std::string> gate,
                                         std::optional<std::string> track) {
  ros_portal_config::AgentConfig agent;
  agent.name = name;
  agent.dispatch_url = "https://example.com/" + name;
  agent.wakeword_topic = "/" + name + "/detected";
  agent.ros_audio_topic = std::move(gate);
  agent.agent_audio_track = std::move(track);
  return agent;
}

class AgentSessionTest : public ::testing::Test {
protected:
  // Agents 0 and 1 share a gate and a track; agent 2 has its own gate and no track.
  AgentSession session_{{makeAgent("hey-ros", "/mic", "/agent/speech"), makeAgent("teleop", "/mic", "/agent/speech"),
                         makeAgent("other", "/mic2", std::nullopt)},
                        seconds(15)};
  AgentSession::Clock::time_point t0_{};
};

TEST_F(AgentSessionTest, DispatchesWhenNoAgentRuns) {
  const auto decision = session_.onWakeword(0, false, t0_);
  EXPECT_TRUE(decision.dispatch);
  EXPECT_TRUE(decision.close_gate.empty());
}

TEST_F(AgentSessionTest, IgnoresWakewordWhileDispatchWaitsOrAgentRuns) {
  ASSERT_TRUE(session_.onWakeword(0, false, t0_).dispatch);
  auto decision = session_.onWakeword(1, false, t0_ + seconds(1));
  EXPECT_FALSE(decision.dispatch);
  EXPECT_EQ(decision.running_agent, "hey-ros");

  session_.onAgentJoined("agent-1");
  decision = session_.onWakeword(1, true, t0_ + seconds(30));
  EXPECT_FALSE(decision.dispatch);
  EXPECT_EQ(decision.running_agent, "hey-ros");
}

TEST_F(AgentSessionTest, IgnoresWakewordForAnAgentItDidNotDispatch) {
  const auto decision = session_.onWakeword(0, true, t0_);
  EXPECT_FALSE(decision.dispatch);
  EXPECT_TRUE(decision.running_agent.empty());
}

TEST_F(AgentSessionTest, ExpiredDispatchClosesOnlyAnotherGate) {
  ASSERT_TRUE(session_.onWakeword(0, false, t0_).dispatch);
  auto decision = session_.onWakeword(1, false, t0_ + seconds(16));
  EXPECT_TRUE(decision.dispatch);
  EXPECT_TRUE(decision.close_gate.empty()); // same gate stays open

  decision = session_.onWakeword(2, false, t0_ + seconds(40));
  EXPECT_TRUE(decision.dispatch);
  EXPECT_EQ(decision.close_gate, "/mic");
}

TEST_F(AgentSessionTest, AgentThatLeftWithoutAnEventIsReplaced) {
  ASSERT_TRUE(session_.onWakeword(2, false, t0_).dispatch);
  session_.onAgentJoined("agent-1");
  const auto decision = session_.onWakeword(0, false, t0_ + seconds(1));
  EXPECT_TRUE(decision.dispatch);
  EXPECT_EQ(decision.close_gate, "/mic2");
}

TEST_F(AgentSessionTest, LeaveClosesTheGateOfTheRunningAgentOnly) {
  ASSERT_TRUE(session_.onWakeword(0, false, t0_).dispatch);
  session_.onAgentJoined("agent-1");
  session_.onAgentJoined("agent-2"); // a later agent does not replace the first
  EXPECT_TRUE(session_.onAgentLeft("agent-2").empty());
  EXPECT_EQ(session_.onAgentLeft("agent-1"), "/mic");
  EXPECT_TRUE(session_.onAgentLeft("agent-1").empty());
  EXPECT_TRUE(session_.onWakeword(1, false, t0_ + seconds(1)).dispatch);
}

TEST_F(AgentSessionTest, FailedDispatchClosesTheGateBeforeAJoin) {
  ASSERT_TRUE(session_.onWakeword(0, false, t0_).dispatch);
  EXPECT_TRUE(session_.onDispatchFailed(1).empty());
  EXPECT_EQ(session_.onDispatchFailed(0), "/mic");

  ASSERT_TRUE(session_.onWakeword(0, false, t0_).dispatch);
  session_.onAgentJoined("agent-1");
  EXPECT_TRUE(session_.onDispatchFailed(0).empty());
}

TEST_F(AgentSessionTest, AcceptsAgentAudioOnlyFromTheRunningAgent) {
  EXPECT_TRUE(session_.acceptsAudioTrack("/other/audio", "anyone"));
  EXPECT_FALSE(session_.acceptsAudioTrack("/agent/speech", "agent-1"));

  ASSERT_TRUE(session_.onWakeword(0, false, t0_).dispatch);
  EXPECT_FALSE(session_.acceptsAudioTrack("/agent/speech", "agent-1")); // not joined yet
  session_.onAgentJoined("agent-1");
  EXPECT_TRUE(session_.acceptsAudioTrack("/agent/speech", "agent-1"));
  EXPECT_FALSE(session_.acceptsAudioTrack("/agent/speech", "user-1"));
}

TEST_F(AgentSessionTest, RejectsAnAgentTrackThatTheRunningAgentDoesNotName) {
  ASSERT_TRUE(session_.onWakeword(2, false, t0_).dispatch);
  session_.onAgentJoined("agent-1");
  EXPECT_FALSE(session_.acceptsAudioTrack("/agent/speech", "agent-1"));
}

} // namespace
} // namespace ros_portal
