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
#include <string>

namespace ros_portal::utils {

/// @brief Result of one agent dispatch request.
struct AgentDispatchResult {
  /// @brief True only for an HTTP 201 response.
  bool ok = false;
  /// @brief HTTP status code, or 0 when no response arrived.
  long status = 0;
  /// @brief `dispatch_id` from a successful response body, if present.
  std::string dispatch_id;
  /// @brief Transport error or response body text for a failure.
  std::string error;
};

/// @brief Build the JSON body of a dispatch request.
/// @param room Room that the agent joins.
/// @param robot_identity Participant identity of this robot in @p room.
/// @return `{"room": ..., "robot_identity": ...}` as compact JSON.
std::string agentDispatchBody(const std::string& room, const std::string& robot_identity);

/// @brief POST a dispatch request to @p url with @p token as a bearer token.
///
/// Blocks the caller until a response arrives or @p timeout elapses.
/// @param url Dispatch route, for example `https://<project>.livekit.cloud/agents/<agent>/_/dispatch`.
/// @param token LiveKit room token with an agent endpoint call grant.
/// @param body Request body from agentDispatchBody().
/// @param timeout Upper bound on the whole request, connect included.
/// @return The outcome; `ok` is true only for HTTP 201.
AgentDispatchResult postAgentDispatch(const std::string& url, const std::string& token, const std::string& body,
                                      std::chrono::milliseconds timeout = std::chrono::seconds(10));

} // namespace ros_portal::utils
