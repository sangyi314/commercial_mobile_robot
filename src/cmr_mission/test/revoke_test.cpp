// SPDX-License-Identifier: MIT
#include "cmr_mission/execution_port.hpp"
#include <cmr_interfaces/msg/gate_state.hpp>
#include <cmr_interfaces/srv/execution_lease.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <algorithm>
#include <iostream>
#include <thread>
#include <unistd.h>

using namespace cmr::mission;
using namespace std::chrono_literals;

namespace {
using Action = nav2_msgs::action::NavigateToPose;
using Handle = rclcpp_action::ServerGoalHandle<Action>;
using Lease = cmr_interfaces::srv::ExecutionLease;
using Status = cmr_interfaces::msg::GateState;
using Clock = std::chrono::steady_clock;

void check(bool value, const char *message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}

struct Fixture {
  std::string ns;
  Effect goal_effect;
  std::vector<Event> events;
  int goal_requests{0};
  int cancel_requests{0};
  int gate_revokes{0};
  int renewal_challenges{0};
  std::shared_ptr<Handle> goal;
  Status gate_state;
  std::shared_ptr<rclcpp::Node> client, server, gate;
  rclcpp::executors::SingleThreadedExecutor client_executor, server_executor;
  rclcpp_action::Server<Action>::SharedPtr action;
  rclcpp::Publisher<Status>::SharedPtr publisher;
  rclcpp::Service<Lease>::SharedPtr service;
  std::unique_ptr<NavigationAdapter> nav;
  std::unique_ptr<ExecutionPort> port;

  Fixture(const std::string &name, const std::string &bt)
      : ns("/cmr_test/revoke_" + std::to_string(getpid()) + "_" + name) {
    const Json pose = {{"frame", "map"}, {"position", {{"x", 1}, {"y", 0}, {"z", 0}}},
                       {"orientation", {{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}};
    goal_effect = {"m:1:0", "m", "m.out", "m.out.0", "", EffectKind::Send,
                   Json{{"target", pose}, {"bt", {{"path", bt}, {"sha256", file_sha256(bt)}}}}.dump()};
    client = std::make_shared<rclcpp::Node>("client", ns);
    server = std::make_shared<rclcpp::Node>("server", ns);
    gate = std::make_shared<rclcpp::Node>("execution_gate", ns);
    client_executor.add_node(client);
    client_executor.add_node(gate);
    server_executor.add_node(server);
    action = rclcpp_action::create_server<Action>(
        server, ns + "/nav",
        [&](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal>) {
          ++goal_requests;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [&](std::shared_ptr<Handle> handle) {
          check(goal && goal->get_goal_id() == handle->get_goal_id(),
                "cancel must target the accepted Goal UUID");
          ++cancel_requests;
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [&](std::shared_ptr<Handle> handle) { goal = std::move(handle); });
    AdapterConfig config;
    config.epoch = "owner";
    config.action = ns + "/nav";
    config.accept_ms = 4000;
    config.cancel_ms = 100;
    config.collect_ms = 200;
    auto sink = [&](Event e) {
      events.push_back(std::move(e));
      return true;
    };
    nav = std::make_unique<NavigationAdapter>(client, config, sink);
    port = std::make_unique<ExecutionPort>(client, ExecutionConfig{"run", "owner", ns, true},
                                           *nav, sink);
    publisher = gate->create_publisher<Status>("state", rclcpp::QoS(1).reliable());
    service = gate->create_service<Lease>(
        "lease", [&](Lease::Request::SharedPtr q, Lease::Response::SharedPtr r) {
          r->gate_epoch = "gate";
          r->clock_epoch = "clock";
          r->generation = 1;
          r->ros_ns = 1000000000;
          if (q->operation == "inspect") {
            r->code = "STATUS";
            r->state = "DISARMED";
          } else if (q->operation == "challenge_begin") {
            r->code = "CHALLENGE";
            r->challenge = "grant-challenge";
          } else if (q->operation == "begin") {
            r->code = "GRANTED";
            r->lease_id = "lease";
            r->remaining_ms = 4000;
            gate_state.allowed = true;
            gate_state.state = "ARMED";
            gate_state.identity = q->identity;
            gate_state.lease_id = r->lease_id;
            gate_state.clock_epoch = r->clock_epoch;
          } else if (q->operation == "revoke") {
            check(q->identity == gate_state.identity && q->lease_id == gate_state.lease_id,
                  "Gate revoke must keep the execution identity and lease");
            ++gate_revokes;
            gate_state.allowed = false;
            gate_state.state = "STOPPING";
            r->code = "REVOKED";
            r->state = gate_state.state;
          } else if (q->operation == "challenge_renew") {
            ++renewal_challenges;
          }
        });
    wait([&] { return nav->ready(); }, "fake Action server discovery");
  }

  void pump(bool spin_server = true) {
    if (!gate_state.state.empty()) {
      publisher->publish(gate_state);
    }
    client_executor.spin_some(5ms);
    port->tick();
    nav->tick();
    if (spin_server) {
      server_executor.spin_some(5ms);
    }
    std::this_thread::sleep_for(1ms);
  }

  template<typename Predicate>
  void wait(Predicate ready, const char *message, bool spin_server = true) {
    const auto deadline = Clock::now() + 3s;
    while (!ready() && Clock::now() < deadline) {
      pump(spin_server);
    }
    check(ready(), message);
  }

  bool saw(Kind k, const std::string &prefix = "") const {
    return std::any_of(events.begin(), events.end(), [&](const Event &e) {
      return e.kind == k && e.detail.rfind(prefix, 0) == 0;
    });
  }

  std::string accepted_uuid() const {
    for (const auto &e : events) {
      if (e.kind == Kind::Accepted) {
        return e.uuid;
      }
    }
    return {};
  }

  Effect effect(std::string id, EffectKind kind, std::string uuid = "") const {
    auto e = goal_effect;
    e.id = std::move(id);
    e.kind = kind;
    e.uuid = std::move(uuid);
    return e;
  }

  void authorize_goal() {
    port->execute(goal_effect);
    wait([&] { return saw(Kind::ExecutionContext); }, "inspect");
    port->execute(effect("m:2:5", EffectKind::BeginLease));
    wait([&] { return saw(Kind::ExecutionBind); }, "begin");
    port->execute(effect("m:3:3", EffectKind::SendAuthorized));
    wait([&] { return !accepted_uuid().empty(); }, "authorized Goal accepted");
  }
};

void not_sent(const std::string &bt) {
  Fixture f("not_sent", bt);
  f.nav->execute(f.goal_effect);
  f.nav->execute(f.effect("m:2:2", EffectKind::Revoke));
  f.wait([&] { return f.saw(Kind::Rejected, "NOT_SENT REVOKED"); }, "known unsent Goal");
  check(f.goal_requests == 0 && f.cancel_requests == 0 && !f.nav->faulted(),
        "same-batch Revoke must suppress native dispatch");
}

void late_accept(const std::string &bt, bool conflict) {
  Fixture f(conflict ? "late_conflict" : "late_accept", bt);
  f.nav->execute(f.goal_effect);
  f.pump(false); // Send on the client while the server cannot process the Goal.
  auto revoke = f.effect("m:2:2", EffectKind::Revoke, conflict ? "different-uuid" : "");
  f.nav->execute(revoke);
  f.nav->execute(revoke);
  f.pump(false);
  check(f.goal_requests == 0 && f.cancel_requests == 0, "acceptance withheld");
  f.wait([&] { return !f.accepted_uuid().empty(); }, "delayed Accepted");
  if (conflict) {
    check(f.saw(Kind::Fatal, "REVOKE_UUID_CONFLICT") && f.nav->faulted()
              && f.cancel_requests == 0,
          "late UUID conflict must fault without canceling the wrong handle");
    f.nav->execute(f.effect("m:3:2", EffectKind::Revoke, f.accepted_uuid()));
  }
  f.wait([&] { return f.cancel_requests == 1 && f.goal->is_canceling(); }, "late exact cancel");
  f.nav->execute(f.effect("m:4:2", EffectKind::Revoke, f.accepted_uuid()));
  f.goal->canceled(std::make_shared<Action::Result>());
  f.wait([&] { return f.saw(Kind::CanceledResult); }, "cancel result");
  f.nav->execute(f.effect("m:5:2", EffectKind::Revoke, f.accepted_uuid()));
  f.pump();
  check(f.goal_requests == 1 && f.cancel_requests == 1, "one request per Goal before/after terminal");
}

void gate_independence(const std::string &bt, bool mailbox_closed) {
  Fixture f(mailbox_closed ? "closed" : "conflict", bt);
  f.authorize_goal();
  if (mailbox_closed) {
    f.nav->finalize_shutdown();
  }
  f.port->execute(f.effect("m:4:4", EffectKind::RenewLease, f.accepted_uuid()));
  f.port->execute(f.effect("m:5:2", EffectKind::Revoke, "different-uuid"));
  f.wait([&] {
    return f.saw(Kind::RevokeAck)
           && f.saw(Kind::Fatal, mailbox_closed ? "NAV_REVOKE_QUEUE" : "REVOKE_UUID_CONFLICT");
  }, "Gate ACK and independent navigation fault");
  check(f.gate_revokes == 1 && f.renewal_challenges == 0 && !f.gate_state.allowed
            && f.cancel_requests == 0,
        "fault must still revoke Gate, suppress renewal and preserve Goal identity");
  if (!mailbox_closed) {
    check(f.nav->faulted(), "UUID conflict must latch the adapter fault");
    f.port->execute(f.effect("m:6:2", EffectKind::Revoke, f.accepted_uuid()));
    f.wait([&] { return f.saw(Kind::CancelAck); }, "corrected exact cancel");
    check(f.gate_revokes == 1 && f.cancel_requests == 1, "a repeated Revoke must preserve Gate ACK");
  }
}

void cancel_timeout(const std::string &bt) {
  Fixture f("timeout", bt);
  f.nav->execute(f.goal_effect);
  f.wait([&] { return !f.accepted_uuid().empty(); }, "Goal accepted");
  auto revoke = f.effect("m:2:2", EffectKind::Revoke, f.accepted_uuid());
  f.nav->execute(revoke);
  f.wait([&] {
    return f.saw(Kind::Fatal, "CANCEL_ACK_TIMEOUT")
           && f.saw(Kind::Fatal, "TERMINAL_COLLECTION_TIMEOUT");
  }, "cancel timeouts with server held", false);
  check(!f.saw(Kind::CanceledResult) && f.cancel_requests == 0,
        "failed communication must preserve an unresolved Goal");
  revoke.id = "m:3:2";
  f.nav->execute(revoke);
  f.wait([&] { return f.cancel_requests == 1 && f.goal->is_canceling(); }, "late cancel");
  f.goal->canceled(std::make_shared<Action::Result>());
  f.wait([&] { return f.saw(Kind::CanceledResult); }, "terminal result after timeout");
  check(f.cancel_requests == 1, "no redispatch when cancel times out");
}
} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    check(argc == 2, "expected path to frozen test behavior tree");
    not_sent(argv[1]);
    late_accept(argv[1], false);
    late_accept(argv[1], true);
    gate_independence(argv[1], false);
    gate_independence(argv[1], true);
    cancel_timeout(argv[1]);
    std::cout << "PASS Revoke with fake Action and lease peers\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
