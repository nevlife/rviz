// Copyright (c) 2026, nevlife. SPDX-License-Identifier: BSD-3-Clause

#ifndef RVIZ_DEFAULT_PLUGINS__DISPLAYS__LATENCY_LOG_HPP_
#define RVIZ_DEFAULT_PLUGINS__DISPLAYS__LATENCY_LOG_HPP_

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>

#include "builtin_interfaces/msg/time.hpp"

namespace rviz_default_plugins
{

/// RVIZ_LATENCY_LOG=<file>: one line "<kind> <steady_clock ns> <age_us>" each time a message reaches the GPU
/// (texture written, cloud drawn), age = system clock now - header.stamp. For measurements;
/// unset writes nothing.
inline void logLatency(const char * kind, const builtin_interfaces::msg::Time & stamp)
{
  static std::FILE * file = [] {
      const char * path = std::getenv("RVIZ_LATENCY_LOG");
      return path != nullptr ? std::fopen(path, "a") : nullptr;
    }();
  if (file == nullptr) {
    return;
  }
  static std::mutex mutex;
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const double age_us = std::chrono::duration<double, std::micro>(now).count() -
    (static_cast<double>(stamp.sec) * 1e6 + static_cast<double>(stamp.nanosec) * 1e-3);
  const auto steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  std::lock_guard<std::mutex> lock(mutex);
  std::fprintf(file, "%s %lld %.0f\n", kind, static_cast<long long>(steady), age_us);
  std::fflush(file);
}

}  // namespace rviz_default_plugins

#endif  // RVIZ_DEFAULT_PLUGINS__DISPLAYS__LATENCY_LOG_HPP_
