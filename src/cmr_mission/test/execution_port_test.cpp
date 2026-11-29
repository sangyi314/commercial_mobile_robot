// SPDX-License-Identifier: MIT
#include "cmr_mission/execution_port.hpp"
#include "cmr_mission/effect_sequence.hpp"
#include <unistd.h>
#include <cmr_interfaces/srv/execution_lease.hpp>
#include <thread>
#include <iostream>
#include <stdexcept>
using namespace cmr::mission;

static void check(bool v, const char *s) {
  if (!v) {
    throw std::runtime_error(s);
  }
}

static Record active_attempt() {
  Record r;
  r.request.mission_id = "m";
  r.epoch = "owner";
  r.operation = "m.out";
  r.attempt = "m.out.0";
  r.phase = Phase::SendPending;
  r.goal_terminal = false;
  return r;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto ns = "/cmr_test/port_capacity_" + std::to_string(getpid());
    auto node = std::make_shared<rclcpp::Node>("port_capacity", ns);
    {
      AdapterConfig cfg;
      cfg.epoch = "owner";
      cfg.action = ns + "/unused_action";
      NavigationAdapter adapter(node, cfg, [](Event) { return true; });
      ExecutionPort port(node, {"run", "owner", ns, true}, adapter, [](Event) { return true; });
      Effect e;
      e.mission = "m";
      e.operation = "m.out";
      e.attempt = "m.out.0";
      e.owner_epoch = "owner";
      e.kind = EffectKind::Send;
      for (int i = 0; i < 32; ++i) {
        e.id = std::to_string(i);
        port.execute(e);
      }
      bool rejected = false;
      try {
        e.id = "overflow";
        port.execute(e);
      } catch (const std::runtime_error &) {
        rejected = true;
      }
      check(rejected && port.faulted(), "queue overflow must latch failure");
      port.tick();
      check(port.faulted(), "draining must not clear failure");
      rejected = false;
      try {
        e.id = "late-send";
        port.execute(e);
      } catch (const std::runtime_error &) {
        rejected = true;
      }
      check(rejected, "late send cannot recover failed port");
      e.kind = EffectKind::Revoke;
      e.id = "emergency";
      port.execute(e);
      port.tick();
      port.begin_shutdown();
      port.stop();
      adapter.finalize_shutdown();
    }
    {
      using Lease = cmr_interfaces::srv::ExecutionLease;
      int inspected = 0;
      int revoked = 0;
      int begun = 0;
      int contexts = 0;
      auto service = node->create_service<Lease>(
          ns + "/lease", [&](Lease::Request::SharedPtr q, Lease::Response::SharedPtr r) {
            r->gate_epoch = "unit-gate";
            r->clock_epoch = "unit-clock";
            r->ros_ns = 1000000000;
            if (q->operation == "inspect") {
              ++inspected;
              r->code = "STATUS";
              r->state = "DISARMED";
            } else if (q->operation == "revoke") {
              ++revoked;
              r->code = "REVOKED";
              r->state = "STOPPING";
            } else {
              ++begun;
              r->code = "DENIED";
              r->state = "DISARMED";
            }
          });
      AdapterConfig cfg;
      cfg.epoch = "owner";
      cfg.action = ns + "/unused_action";
      NavigationAdapter adapter(node, cfg, [](Event) { return true; });
      ExecutionPort *handle = nullptr;
      ExecutionPort port(node, {"run", "owner", ns, true}, adapter, [&](Event e) {
        if (e.kind == Kind::ExecutionContext) {
          ++contexts;
          Effect r{"after-context", "m", "m.out", "m.out.0", "", EffectKind::Revoke, {}, "owner"};
          handle->execute(r);
        }
        return true;
      });
      handle = &port;
      port.observe_active(active_attempt());
      port.execute({"reserve", "m", "m.out", "m.out.0", "", EffectKind::Send, {}, "owner"});
      port.execute({"cancel-before-inspect", "m", "m.out", "m.out.0", "", EffectKind::Revoke,
                    {}, "owner"});
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(node);
      auto until = std::chrono::steady_clock::now() + std::chrono::seconds(4);
      while (std::chrono::steady_clock::now() < until && revoked == 0) {
        port.tick();
        executor.spin_some(std::chrono::milliseconds(5));
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      check(inspected == 1 && contexts == 1 && revoked == 1 && begun == 0,
            "early cancel must inspect then revoke; never Begin or send Goal");
      port.stop();
      adapter.finalize_shutdown();
      executor.cancel();
      executor.remove_node(node);
    }
    {
      AdapterConfig cfg;
      cfg.epoch = "owner";
      cfg.action = ns + "/unused_action";
      NavigationAdapter adapter(node, cfg, [](Event) { return true; });
      ExecutionPort port(node, {"run", "owner", ns, true}, adapter, [](Event) { return true; });
      port.observe_active(active_attempt());
      port.execute({"m:1:0", "m", "m.out", "m.out.0", "", EffectKind::Send, {}, "owner"});
      port.tick();
      for (unsigned n = 1; n <= 5000; ++n) {
        Effect e{"m:" + std::to_string(n) + ":4", "m", "m.out", "m.out.0", "",
                 EffectKind::RenewLease, {}, "owner"};
        check(renew_effect_sequence(e) == n, "canonical receipt version");
        port.execute(e);
        port.tick();
      }
      port.execute({"m:1:4", "m", "m.out", "m.out.0", "", EffectKind::RenewLease, {}, "owner"});
      port.tick();
      check(!port.faulted(), "5000 renew receipts must not exhaust structural dedup history");
      check(port.resources().effects.current == 1 && port.resources().duplicates == 1,
            "renewals use only the live attempt's version watermark");
      for (const std::string id :
           {"m:0:4", "m:01:4", "m:1x:4", "other:1:4", "m:18446744073709551616:4", "m:1:0"}) {
        bool rejected = false;
        try {
          renew_effect_sequence({id, "m", "m.out", "m.out.0", "", EffectKind::RenewLease});
        } catch (const std::invalid_argument &) {
          rejected = true;
        }
        check(rejected, "malformed renew ID rejected");
      }
      port.stop();
      adapter.finalize_shutdown();
    }
    // Delivery refuses admission without a ready server. Exercise the adapter's separate
    // readiness deadline for a server that is unavailable after authorization.
    {
      AdapterConfig config;
      config.epoch = "owner";
      config.action = ns + "/unavailable_action";
      config.readiness_ms = 20;
      std::vector<Event> events;
      NavigationAdapter adapter(node, config, [&](Event event) {
        events.push_back(std::move(event));
        return true;
      });
      adapter.observe_active(AttemptScope{"m", "m.out", "m.out.0", true});
      adapter.execute({"authorized", "m", "m.out", "m.out.0", "", EffectKind::Send, {}, "owner"});
      adapter.tick();
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      adapter.tick();
      adapter.tick();
      check(events.size() == 1 && events.front().kind == Kind::Rejected
                && events.front().uuid.empty()
                && events.front().detail == "NOT_SENT READINESS_TIMEOUT",
            "unavailable server must time out without a native Goal");
      adapter.finalize_shutdown();
    }
    node.reset();
    rclcpp::shutdown();
    std::cout
        << "PASS bounded port overload and fail-closed latch; API unit, no Action Server/Goal\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << "\n";
    rclcpp::shutdown();
    return 1;
  }
}
