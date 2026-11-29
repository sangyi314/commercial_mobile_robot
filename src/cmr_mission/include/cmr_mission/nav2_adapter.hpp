// SPDX-License-Identifier: MIT
#pragma once
#include "mission_store.hpp"
#include <rclcpp/rclcpp.hpp>
#include <functional>
#include <map>

namespace cmr::mission {
struct AttemptScope {
  std::string mission, operation, attempt;
  bool motion_allowed{};

  bool matches(const Effect &e) const {
    return mission == e.mission && operation == e.operation && attempt == e.attempt;
  }
};

struct ResourceCount {
  std::size_t current{}, peak{};
  std::uint64_t created{}, released{};

  void add() {
    ++created;
    if (++current > peak) {
      peak = current;
    }
  }
  void remove(std::size_t n = 1) {
    current -= n;
    released += n;
  }
};

struct PortResources {
  ResourceCount contexts, goals, effects, rpcs, events, commands;
  std::uint64_t duplicates{}, late_effects{}, late_callbacks{};
  std::map<std::string, std::size_t> retained;
};

struct AdapterConfig {
  std::string action;
  std::string epoch;
  int readiness_ms{1500};
  int accept_ms{1500};
  int execute_ms{10000};
  int cancel_ms{1000};
  int collect_ms{3000};
  bool use_standard_nav2_endpoint{false};
  std::function<std::int64_t()> source_now_ns;
};

class NavigationAdapter final {
  struct Impl;
  std::shared_ptr<Impl> p;

public:
  using EventSink = std::function<bool(Event)>;
  NavigationAdapter(rclcpp::Node::SharedPtr, AdapterConfig, EventSink);
  ~NavigationAdapter();
  void execute(const Effect &);
  void observe_active(const std::optional<AttemptScope> &);
  bool resolved(const Effect &) const;
  // Returns the reason to retain this scope, or releases its terminal Goal.
  const char *retire(const Effect &, bool goal_expected);
  PortResources resources() const;
  void tick();                           // executor thread only
  void begin_shutdown();                 // executor: prohibit new sends while collecting old goals
  void finalize_shutdown();                           // executor no longer executes callbacks after this
  bool faulted() const;
  bool ready() const;
};
} // namespace cmr::mission
