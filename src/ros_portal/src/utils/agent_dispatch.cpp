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

#include <curl/curl.h>

#include <memory>
#include <nlohmann/json.hpp>

namespace ros_portal::utils {

namespace {

std::size_t appendResponse(char* data, std::size_t size, std::size_t count, void* user) {
  static_cast<std::string*>(user)->append(data, size * count);
  return size * count;
}

} // namespace

std::string agentDispatchBody(const std::string& room, const std::string& robot_identity) {
  return nlohmann::json{{"room", room}, {"robot_identity", robot_identity}}.dump();
}

AgentDispatchResult postAgentDispatch(const std::string& url, const std::string& token, const std::string& body,
                                      std::chrono::milliseconds timeout) {
  // Function-local statics initialize once and thread-safely.
  static const CURLcode global_init = curl_global_init(CURL_GLOBAL_DEFAULT);
  AgentDispatchResult result;
  const std::unique_ptr<CURL, decltype(&curl_easy_cleanup)> curl(global_init == CURLE_OK ? curl_easy_init() : nullptr,
                                                                 &curl_easy_cleanup);
  if (!curl) {
    result.error = "failed to initialize libcurl";
    return result;
  }
  const std::string authorization = "Authorization: Bearer " + token;
  curl_slist* raw_headers = curl_slist_append(nullptr, authorization.c_str());
  raw_headers = curl_slist_append(raw_headers, "Content-Type: application/json");
  const std::unique_ptr<curl_slist, decltype(&curl_slist_free_all)> headers(raw_headers, &curl_slist_free_all);
  std::string response;
  curl_easy_setopt(curl.get(), CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl.get(), CURLOPT_HTTPHEADER, headers.get());
  curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDS, body.c_str());
  curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDSIZE, static_cast<long>(body.size()));
  curl_easy_setopt(curl.get(), CURLOPT_TIMEOUT_MS, static_cast<long>(timeout.count()));
  // Signals are unsafe in a multithreaded process.
  curl_easy_setopt(curl.get(), CURLOPT_NOSIGNAL, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, &appendResponse);
  curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &response);

  const CURLcode code = curl_easy_perform(curl.get());
  if (code != CURLE_OK) {
    result.error = curl_easy_strerror(code);
    return result;
  }
  curl_easy_getinfo(curl.get(), CURLINFO_RESPONSE_CODE, &result.status);
  result.ok = result.status == 201;
  if (!result.ok) {
    result.error = response;
    return result;
  }
  const auto json = nlohmann::json::parse(response, nullptr, false);
  if (json.is_object() && json.contains("dispatch_id") && json["dispatch_id"].is_string()) {
    result.dispatch_id = json["dispatch_id"].get<std::string>();
  }
  return result;
}

} // namespace ros_portal::utils
