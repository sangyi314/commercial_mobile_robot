// SPDX-License-Identifier: MIT
#include "cmr_mission/execution_port.hpp"
#include <cmr_interfaces/msg/gate_state.hpp>
#include <cmr_interfaces/msg/stop_report.hpp>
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
using Report = cmr_interfaces::msg::StopReport;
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
  int renewals{0};
  int resets{0};
  int reset_attempts{0};
  bool reset_qualified{true};
  bool stop_reports{false};
  bool hold_grant{false};
  std::string gate_epoch{"gate"};
  std::string clock_epoch{"clock"};
  std::int64_t revoked_ros_ns{0};
  std::shared_ptr<rmw_request_id_t> grant_header;
  Lease::Response::SharedPtr grant_response;
  std::shared_ptr<Handle> goal;
  Status gate_state;
  std::shared_ptr<rclcpp::Node> client, server, gate, observer;
  rclcpp::executors::SingleThreadedExecutor client_executor, server_executor;
  rclcpp_action::Server<Action>::SharedPtr action;
  rclcpp::Publisher<Status>::SharedPtr publisher;
  rclcpp::Publisher<Report>::SharedPtr report_publisher;
  rclcpp::Service<Lease>::SharedPtr service;
  std::unique_ptr<NavigationAdapter> nav;
  std::unique_ptr<ExecutionPort> port;

  Fixture(const std::string &name, const std::string &bt)
      : ns("/cmr_test/revoke_" + std::to_string(getpid()) + "_" + name) {
    const Json pose = {{"frame", "map"}, {"position", {{"x", 1}, {"y", 0}, {"z", 0}}},
                       {"orientation", {{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}};
    goal_effect = {"m:1:0", "m", "m.out", "m.out.0", "", EffectKind::Send,
                   Json{{"target", pose}, {"bt", {{"path", bt}, {"sha256", file_sha256(bt)}}}}.dump(),
                   "owner"};
    client = std::make_shared<rclcpp::Node>("client", ns);
    server = std::make_shared<rclcpp::Node>("server", ns);
    gate = std::make_shared<rclcpp::Node>("execution_gate", ns);
    observer = std::make_shared<rclcpp::Node>("execution_observer", ns);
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
    publish_owner();
    publisher = gate->create_publisher<Status>("state", rclcpp::QoS(1).reliable());
    report_publisher = observer->create_publisher<Report>("stop_report", rclcpp::QoS(1).reliable());
    service = gate->create_service<Lease>(
        "lease", [&](std::shared_ptr<rmw_request_id_t> header, Lease::Request::SharedPtr q) {
          auto r = std::make_shared<Lease::Response>();
          r->gate_epoch = gate_epoch;
          r->clock_epoch = clock_epoch;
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
            ++gate_state.generation;
          } else if (q->operation == "revoke") {
            check(q->identity == gate_state.identity && q->lease_id == gate_state.lease_id,
                  "Gate revoke must keep the execution identity and lease");
            ++gate_revokes;
            if (gate_state.allowed) {
              ++gate_state.generation;
            }
            revoked_ros_ns = gate_state.ros_ns;
            gate_state.allowed = false;
            gate_state.state = "STOPPING";
            r->code = "REVOKED";
            r->state = gate_state.state;
          } else if (q->operation == "challenge_renew") {
            ++renewal_challenges;
            r->code = "CHALLENGE";
            r->challenge = "renew-challenge";
          } else if (q->operation == "renew") {
            ++renewals;
            r->code = "RENEWED";
            r->state = "ARMED";
            r->remaining_ms = 4000;
          } else if (q->operation == "reset") {
            ++reset_attempts;
            check(!gate_state.allowed && q->old_goal_resolved && q->identity == gate_state.identity
                      && q->lease_id == gate_state.lease_id,
                  "reset must bind the resolved Goal and exact revoked lease");
            if (reset_qualified) {
              ++resets;
              gate_state.state = "DISARMED";
              ++gate_state.generation;
              r->code = "RESET_DISARMED";
            } else {
              r->code = "RESET_UNQUALIFIED";
            }
            r->state = gate_state.state;
          }
          r->generation = gate_state.generation;
          r->ros_ns = gate_state.ros_ns;
          if (q->operation == "begin" && hold_grant) {
            grant_header = std::move(header);
            grant_response = std::move(r);
          } else {
            service->send_response(*header, *r);
          }
        });
    wait([&] { return nav->ready(); }, "fake Action server discovery");
  }

  void pump(bool spin_server = true) {
    gate_state.ros_ns += 10000000;
    if (!gate_state.state.empty()) {
      publisher->publish(gate_state);
    }
    if (stop_reports && gate_state.state == "STOPPING") {
      Report report;
      report.identity = gate_state.identity;
      report.clock_epoch = gate_state.clock_epoch;
      report.lease_id = gate_state.lease_id;
      report.generation = gate_state.generation;
      report.synthetic = true;
      report.verdict = "STOPPED";
      report.from_ros_ns = gate_state.ros_ns - 3000000000LL;
      report.to_ros_ns = gate_state.ros_ns;
      report.max_gap_ns = 100000000;
      report.samples = 31;
      report.evidence_ref = "synthetic/revoke_test";
      report_publisher->publish(report);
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

  void publish_owner(bool goal_terminal = false) {
    Record active;
    active.request.mission_id = goal_effect.mission;
    active.epoch = goal_effect.owner_epoch;
    active.operation = goal_effect.operation;
    active.attempt = goal_effect.attempt;
    active.phase = goal_terminal ? Phase::None : Phase::SendPending;
    active.goal_terminal = goal_terminal;
    port->observe_active(active);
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
    port->execute(effect(goal_effect.mission + ":2:5", EffectKind::BeginLease));
    wait([&] { return saw(Kind::ExecutionBind); }, "begin");
    port->execute(effect(goal_effect.mission + ":3:3", EffectKind::SendAuthorized));
    wait([&] { return !accepted_uuid().empty(); }, "authorized Goal accepted");
  }

  void begin_stop_reports() {
    gate_state.ros_ns = revoked_ros_ns + 3000000000LL;
    stop_reports = true;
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
  check(f.cancel_requests == 1 && !f.saw(Kind::CancelAck) && f.nav->resources().rpcs.current == 0,
        "late cancel response cannot resolve or redispatch the Goal");
}

void retention(const std::string &bt) {
  Fixture f("retention", bt);
  f.authorize_goal();
  f.port->observe_active({});
  f.port->execute(f.effect("m:7:6", EffectKind::ResetLease, f.accepted_uuid()));
  f.wait([&] { return f.saw(Kind::RevokeAck); }, "reset intent first needs revocation");
  f.begin_stop_reports();
  f.wait([&] { return f.saw(Kind::Stop); }, "stop before native terminal");
  check(f.resets == 0 && f.port->resources().contexts.current == 1
            && f.nav->resources().goals.current == 1
            && f.port->resources().retained.count("GOAL_UNRESOLVED"),
        "owner release and stop cannot bypass unresolved native Goal");

  f.stop_reports = false;
  const auto expires = Clock::now() + 220ms;
  while (Clock::now() < expires) {
    f.pump();
  }
  const auto old_uuid = f.goal->get_goal_id();
  f.goal->succeed(std::make_shared<Action::Result>());
  f.wait([&] { return f.saw(Kind::Succeeded); }, "native terminal");
  check(f.reset_attempts == 0 && f.port->resources().contexts.current == 1,
        "expired stop cannot authorize Reset or release");

  f.reset_qualified = false;
  f.stop_reports = true;
  f.wait([&] { return f.reset_attempts > 0; }, "qualified local stop reaches Gate");
  check(f.resets == 0 && f.port->resources().contexts.current == 1,
        "Gate Reset denial retains the Context");
  f.reset_qualified = true;
  f.wait([&] { return f.port->resources().contexts.current == 0; }, "qualified Reset releases");

  // Exercise the actual Action feedback subscription with an obsolete wire UUID.
  auto feedback = f.server->create_publisher<Action::Impl::FeedbackMessage>(
      f.ns + "/nav/_action/feedback", rclcpp::QoS(10));
  f.wait([&] { return feedback->get_subscription_count() != 0; }, "feedback hook discovery");
  Action::Impl::FeedbackMessage old_feedback;
  old_feedback.goal_id.uuid = old_uuid;
  const auto previous_events = f.events.size();
  for (int i = 0; i < 5; ++i) {
    feedback->publish(old_feedback);
    f.pump();
  }
  check(f.events.size() == previous_events && f.nav->resources().goals.current == 0,
        "feedback for a retired native UUID must not reach Store");
  std::cout << "PASS unresolved Goal, missing/expired stop, Reset denial, stale native feedback\n";
}

void late_grant(const std::string &bt) {
  Fixture f("late_grant", bt);
  f.hold_grant = true;
  f.port->execute(f.goal_effect);
  f.wait([&] { return f.saw(Kind::ExecutionContext); }, "inspect before delayed RPC");
  const auto begin = f.effect("m:2:5", EffectKind::BeginLease);
  f.port->execute(begin);
  f.wait([&] { return f.grant_response && f.gate_state.allowed; }, "withheld granted response");
  check(f.port->resources().rpcs.current == 1, "one tracked request");
  f.wait([&] {
    return f.saw(Kind::Fatal, "EXECUTION RPC_TIMEOUT begin") && f.saw(Kind::RevokeAck);
  }, "timeout discovers and revokes the possibly granted lease");
  f.service->send_response(*f.grant_header, *f.grant_response);
  f.port->execute(f.effect("m:3:3", EffectKind::SendAuthorized));
  f.port->execute(begin);
  for (int i = 0; i < 6; ++i) {
    f.pump();
  }
  check(!f.saw(Kind::ExecutionBind) && f.goal_requests == 0 && !f.gate_state.allowed
            && f.port->resources().rpcs.current == 0,
        "expired Grant cannot bind or open a native Goal");

  f.port->observe_active({});
  f.port->execute(f.effect("m:7:6", EffectKind::ResetLease));
  f.gate_epoch = "new-gate";
  f.clock_epoch = "new-clock";
  f.gate_state.clock_epoch = f.clock_epoch;
  f.gate_state.identity.gate_epoch = f.gate_epoch;
  f.begin_stop_reports();
  for (int i = 0; i < 6; ++i) {
    f.pump();
  }
  check(f.resets == 0 && f.port->resources().contexts.current == 1,
        "another Gate epoch must never supply old stop proof");
  std::cout << "PASS removed late Grant, revoked possible lease, new Gate epoch cannot retire old lease\n";
}

void stress(const std::string &bt) {
  constexpr int attempts = 1000;
  Fixture f("stress", bt);
  auto first_send = f.goal_effect;
  auto first_authorized = f.effect("m:3:3", EffectKind::SendAuthorized);
  for (int i = 0; i < attempts; ++i) {
    f.events.clear();
    f.stop_reports = false;
    auto &send = f.goal_effect;
    send.mission = "m" + std::to_string(i);
    send.operation = send.mission + (i % 2 ? ".return" : ".out");
    send.attempt = send.operation + ".0";
    send.id = send.mission + ":1:0";
    if (i == 0) {
      first_send = send;
      first_authorized = f.effect(send.mission + ":3:3", EffectKind::SendAuthorized);
    }
    f.publish_owner();
    f.authorize_goal();
    f.port->execute(send);
    f.port->execute(f.effect(send.mission + ":3:3", EffectKind::SendAuthorized));
    for (int v = 8; v >= 4; --v) {
      f.port->execute(f.effect(send.mission + ":" + std::to_string(v) + ":4", EffectKind::RenewLease));
    }
    f.wait([&] { return f.renewals == i + 1; }, "active Renew respected, older versions coalesced");

    f.goal->succeed(std::make_shared<Action::Result>());
    f.wait([&] { return f.saw(Kind::Succeeded); }, "native Goal terminal before retirement");
    f.publish_owner(true); // Store still depends on the outbound evidence in WaitHandover.
    f.port->execute(f.effect(send.mission + ":10:2", EffectKind::Revoke, f.accepted_uuid()));
    f.wait([&] { return f.saw(Kind::RevokeAck); }, "Gate revoked");
    f.begin_stop_reports();
    f.wait([&] { return f.saw(Kind::Stop); }, "matching independent stop input");
    check(f.port->resources().contexts.current == 1 && f.nav->resources().goals.current == 1,
          "WaitHandover must keep its evidence provider");
    f.port->observe_active({});
    f.port->execute(f.effect(send.mission + ":11:6", EffectKind::ResetLease, f.accepted_uuid()));
    f.wait([&] { return f.port->resources().contexts.current == 0; }, "reset and reclaim");
    check(f.nav->resources().goals.current == 0 && f.port->resources().effects.current == 0
              && f.port->resources().rpcs.current == 0 && !f.port->faulted() && !f.nav->faulted(),
          "only unreclaimed live resources count against capacity");
  }

  f.port->execute(first_send);
  f.port->execute(first_authorized);
  first_authorized.kind = EffectKind::Send;
  f.nav->execute(first_authorized);
  f.pump();
  auto execution = f.port->resources();
  auto navigation = f.nav->resources();
  check(f.goal_requests == attempts && f.gate_revokes == attempts && f.resets == attempts
            && execution.contexts.created == attempts && execution.contexts.released == attempts
            && navigation.goals.created == attempts && navigation.goals.released == attempts
            && execution.effects.created > 4096 && execution.effects.current == 0
            && execution.late_effects >= 2 && navigation.late_effects >= 1,
        "historical Send and SendAuthorized cannot open another Context or Goal");
  std::cout << "LIFECYCLE_STRESS "
            << Json{{"attempts", attempts}, {"contexts_released", execution.contexts.released},
                    {"goals_released", navigation.goals.released},
                    {"nonrenew_effects", execution.effects.created}, {"renew_effects", attempts * 5},
                    {"renew_rpcs", f.renewals}, {"context_peak", execution.contexts.peak},
                    {"goal_peak", navigation.goals.peak}, {"effect_peak", execution.effects.peak},
                    {"execution_event_peak", execution.events.peak},
                    {"navigation_event_peak", navigation.events.peak},
                    {"execution_rpc_peak", execution.rpcs.peak}, {"duplicates", execution.duplicates},
                    {"gate_resets", f.resets}, {"late_execution", execution.late_effects},
                    {"late_navigation", navigation.late_effects}}.dump()
            << '\n';
}
} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    check(argc == 2 || argc == 3, "expected path to frozen test behavior tree and optional case");
    if (argc == 2) {
      not_sent(argv[1]);
      late_accept(argv[1], false);
      late_accept(argv[1], true);
      gate_independence(argv[1], false);
      gate_independence(argv[1], true);
      cancel_timeout(argv[1]);
      std::cout << "PASS Revoke with fake Action and lease peers\n";
    } else {
      const std::string mode = argv[2];
      if (mode == "retention") {
        retention(argv[1]);
      } else if (mode == "late_grant") {
        late_grant(argv[1]);
      } else if (mode == "stress") {
        stress(argv[1]);
      } else {
        throw std::runtime_error("unknown lifecycle test");
      }
    }
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
