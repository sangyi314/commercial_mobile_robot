// SPDX-License-Identifier: MIT
#pragma once
#include "nav2_adapter.hpp"

namespace cmr::mission {
struct ExecutionConfig {
  std::string run;
  std::string owner;
  std::string ns;
  bool synthetic_observations{true};
};

// Owner calls execute only to enqueue persisted effects; ROS work stays on executor.
class ExecutionPort final : public Port {
  struct Impl;
  std::shared_ptr<Impl> p;

public:
  ExecutionPort(rclcpp::Node::SharedPtr, ExecutionConfig, NavigationAdapter &,
                NavigationAdapter::EventSink);
  ~ExecutionPort();
  bool faulted() const;
  bool evidence_current(const Record &, std::uint64_t generation) const;
  void observe_active(const std::optional<Record> &) override;
  void execute(const Effect &) override;
  PortResources resources() const; // executor only
  void tick();
  void begin_shutdown();
  void stop();
};
} // namespace cmr::mission
