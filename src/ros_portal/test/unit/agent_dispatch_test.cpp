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

#include "ros_portal/utils/agent_dispatch.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <nlohmann/json.hpp>
#include <string>
#include <thread>

namespace ros_portal::utils {
namespace {

/// One-shot HTTP server on 127.0.0.1 that records the request and sends a canned response.
class OneShotServer {
public:
  /// @param response Raw HTTP response, or empty to hold the connection without a reply.
  explicit OneShotServer(std::string response) : response_(std::move(response)) {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
      ADD_FAILURE() << "socket() failed";
      return;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t length = sizeof(address);
    EXPECT_EQ(::bind(listen_fd_, reinterpret_cast<sockaddr*>(&address), length), 0);
    EXPECT_EQ(::listen(listen_fd_, 1), 0);
    ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&address), &length);
    port_ = ntohs(address.sin_port);
    thread_ = std::thread([this] { serve(); });
  }

  ~OneShotServer() {
    if (listen_fd_ < 0) {
      return;
    }
    ::shutdown(listen_fd_, SHUT_RDWR);
    thread_.join();
    ::close(listen_fd_);
  }

  OneShotServer(const OneShotServer&) = delete;
  OneShotServer& operator=(const OneShotServer&) = delete;

  std::string url() const { return "http://127.0.0.1:" + std::to_string(port_) + "/agents/hey-ros/_/dispatch"; }
  /// Valid after the client call returns.
  const std::string& request() const { return request_; }

private:
  void serve() {
    const int client = ::accept(listen_fd_, nullptr, nullptr);
    if (client < 0) {
      return;
    }
    char buffer[4096];
    // Read until the JSON body ends; the test bodies are small objects.
    while (request_.empty() || request_.back() != '}') {
      const auto received = ::recv(client, buffer, sizeof(buffer), 0);
      if (received <= 0) {
        break;
      }
      request_.append(buffer, static_cast<std::size_t>(received));
    }
    if (response_.empty()) {
      // Hold the connection until the client times out and closes it.
      while (::recv(client, buffer, sizeof(buffer), 0) > 0) {
      }
    } else {
      ::send(client, response_.data(), response_.size(), 0);
    }
    ::close(client);
  }

  std::string response_;
  int listen_fd_ = -1;
  std::uint16_t port_ = 0;
  std::string request_;
  std::thread thread_;
};

std::string httpResponse(int status, const std::string& reason, const std::string& body) {
  return "HTTP/1.1 " + std::to_string(status) + " " + reason +
         "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) +
         "\r\nConnection: close\r\n\r\n" + body;
}

TEST(AgentDispatchTest, BodyCarriesRoomAndRobotIdentity) {
  const auto body = nlohmann::json::parse(agentDispatchBody("lab \"1\"", "robot-1"));
  EXPECT_EQ(body, (nlohmann::json{{"room", "lab \"1\""}, {"robot_identity", "robot-1"}}));
}

TEST(AgentDispatchTest, CreatedResponseSucceedsAndSendsBearerTokenAndBody) {
  const OneShotServer server(httpResponse(201, "Created", R"({"dispatch_id":"AD_1","room":"lab"})"));
  const auto body = agentDispatchBody("lab", "robot-1");
  const auto result = postAgentDispatch(server.url(), "tok", body);
  EXPECT_TRUE(result.ok);
  EXPECT_EQ(result.status, 201);
  EXPECT_EQ(result.dispatch_id, "AD_1");
  const auto& request = server.request();
  EXPECT_EQ(request.rfind("POST /agents/hey-ros/_/dispatch HTTP/1.1\r\n", 0), 0U) << request;
  EXPECT_NE(request.find("Authorization: Bearer tok\r\n"), std::string::npos) << request;
  EXPECT_NE(request.find("Content-Type: application/json\r\n"), std::string::npos) << request;
  EXPECT_EQ(request.substr(request.size() - body.size()), body);
}

TEST(AgentDispatchTest, ForbiddenResponseFails) {
  const OneShotServer server(httpResponse(403, "Forbidden", R"({"error":"forbidden"})"));
  const auto result = postAgentDispatch(server.url(), "tok", agentDispatchBody("lab", "robot-1"));
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, 403);
  EXPECT_NE(result.error.find("forbidden"), std::string::npos);
}

TEST(AgentDispatchTest, SilentServerTimesOut) {
  const OneShotServer server("");
  const auto start = std::chrono::steady_clock::now();
  const auto result =
      postAgentDispatch(server.url(), "tok", agentDispatchBody("lab", "robot-1"), std::chrono::milliseconds(200));
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, 0);
  EXPECT_FALSE(result.error.empty());
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5));
}

TEST(AgentDispatchTest, ClosedPortFailsToConnect) {
  std::string url;
  {
    // The server closes before the request, so its port refuses the connection.
    const OneShotServer server("");
    url = server.url();
  }
  const auto result = postAgentDispatch(url, "tok", agentDispatchBody("lab", "robot-1"), std::chrono::seconds(2));
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, 0);
  EXPECT_FALSE(result.error.empty());
}

} // namespace
} // namespace ros_portal::utils
