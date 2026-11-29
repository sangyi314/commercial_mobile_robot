// SPDX-License-Identifier: MIT
#include "cmr_mission/execution_port.hpp"
#include "cmr_mission/effect_sequence.hpp"
#include <cmr_execution/ros_convert.hpp>
#include <cmr_interfaces/msg/gate_state.hpp>
#include <cmr_interfaces/msg/stop_report.hpp>
#include <cmr_interfaces/srv/execution_lease.hpp>
#include <algorithm>
#include <atomic>
#include <deque>
#include <map>
#include <set>
#include <mutex>
#include <iostream>

namespace cmr::mission {
namespace x = cmr::execution;
using Lease = cmr_interfaces::srv::ExecutionLease;
using Status = cmr_interfaces::msg::GateState;
using Report = cmr_interfaces::msg::StopReport;
using Clock = std::chrono::steady_clock;

struct ExecutionPort::Impl : std::enable_shared_from_this<Impl> {
  enum class Stage { Inspect, WaitContext, Begin, WaitBind, ReadyToSend, Active, Revoke,
                     Revoked, Reset, ResetDone };

  struct Context {
    Effect effect;
    x::Identity who;
    std::string clock;
    std::string lease;
    Stage stage{Stage::Inspect};
    bool rpc{false};
    bool cancelled{false};
    bool has_grant{false};
    bool nav_sent{false};
    bool rejected{false};
    bool revoked{false};
    bool reset_required{false};
    bool fault_reported{false};
    const char *retained{"INSPECT"};
    std::uint64_t ordinal{};
    std::uint64_t generation{};
    std::uint64_t reset_generation{};
    std::uint64_t last_renew_version{};
    x::Ns revoke_ros{}, last_report_end{};
    Clock::time_point started{};
    Clock::time_point retry{};
    Clock::time_point valid_until{};
    Clock::time_point last_stop{};
    Clock::time_point stop_received{};
    std::optional<Effect> authorized;
    std::set<std::string> receipts;
  };

  struct Pending {
    std::int64_t request_id;
    Clock::time_point until;
    std::shared_ptr<Context> context;
    Lease::Request::SharedPtr request;
    Clock::time_point sent;
  };

  ExecutionConfig config;
  rclcpp::Node::WeakPtr node;
  NavigationAdapter *navigation;
  NavigationAdapter::EventSink sink;
  rclcpp::Client<Lease>::SharedPtr client;
  rclcpp::Subscription<Status>::SharedPtr status_sub;
  rclcpp::Subscription<Report>::SharedPtr report_sub;
  std::mutex mutex;
  std::deque<Effect> commands;
  std::deque<Event> events;
  std::map<std::string, std::shared_ptr<Context>> contexts;
  std::map<std::uint64_t, Pending> pending;
  std::optional<AttemptScope> active;
  std::optional<Effect> early_revoke;
  PortResources stats;
  std::atomic<bool> alive{true};
  std::atomic<bool> fault{false};
  bool closing{false};
  std::uint64_t serial{0};
  std::uint64_t token{0};
  std::uint64_t event_seq{0};

  struct Authority {
    Status state;
    Clock::time_point received;
  };

  std::shared_ptr<const Authority> authority;

  struct ReceivedReport {
    Report report;
    Clock::time_point received;
  };

  std::optional<ReceivedReport> deferred_report;

  Event event(const std::shared_ptr<Context> &c, Kind kind, std::string detail) {
    Event e;
    e.id = "execution-" + config.owner + "-" + std::to_string(++event_seq);
    e.mission_id = c->effect.mission;
    e.epoch = config.owner;
    e.operation = c->effect.operation;
    e.attempt = c->effect.attempt;
    // Gate evidence binds to the attempt and lease. The owner supplies the current Goal UUID.
    e.kind = kind;
    e.gate_epoch = c->who.gate;
    e.clock_epoch = c->clock;
    e.synthetic = config.synthetic_observations;
    e.execution_verified = true;
    e.detail = std::move(detail);
    return e;
  }

  void emit(Event e) {
    if (!alive) {
      return;
    }
    if (events.size() >= 64) {
      fault = true;
      std::cerr << "EXECUTION_EVENT_OVERFLOW; no new authorization\n";
      return;
    }
    events.push_back(std::move(e));
    stats.events.add();
  }

  void fail(const std::shared_ptr<Context> &c, const std::string &why) {
    if (!c->fault_reported) {
      c->fault_reported = true;
      emit(event(c, Kind::Fatal, "EXECUTION " + why));
    }
    c->cancelled = true;
    c->authorized.reset();
    c->revoked = false;
    c->stop_received = {};
    c->stage = Stage::Revoke;
    c->retry = Clock::now() + std::chrono::milliseconds(50);
  }

  bool owner_allows_motion(const Effect &effect) {
    std::lock_guard<std::mutex> lock(mutex);
    return active && active->matches(effect) && active->motion_allowed
           && std::none_of(commands.begin(), commands.end(), [&](const Effect &e) {
                return e.kind == EffectKind::Revoke && same_attempt(e, effect);
              });
  }

  void not_sent(const std::shared_ptr<Context> &c) {
    if (!c->nav_sent && !c->rejected) {
      c->rejected = true;
      emit(event(c, Kind::Rejected, "NOT_SENT EXECUTION_CANCEL_OR_FAILURE"));
    }
  }

  Lease::Request::SharedPtr request(const std::shared_ptr<Context> &c, const std::string &op) {
    auto q = std::make_shared<Lease::Request>();
    q->operation = op;
    q->identity = x::to(c->who);
    q->lease_id = c->lease;
    q->request_id = "exec." + config.owner + "." + std::to_string(++serial);
    q->request_seq = serial;
    q->old_goal_resolved = op != "reset" || goal_resolved(c);
    return q;
  }

  void send(const std::shared_ptr<Context> &c, Lease::Request::SharedPtr q) {
    if (!alive || c->rpc || pending.size() >= 8 || !client->service_is_ready()) {
      return;
    }
    const auto t = ++token;
    const auto sent_at = Clock::now();
    auto weak = weak_from_this();
    c->rpc = true;
    try {
      auto f = client->async_send_request(
          q, [weak, t](rclcpp::Client<Lease>::SharedFuture f) {
            if (auto self = weak.lock(); self && self->alive) {
              const auto it = self->pending.find(t);
              if (it == self->pending.end()) {
                ++self->stats.late_callbacks;
                return;
              }
              auto pending = std::move(it->second);
              self->pending.erase(it);
              self->stats.rpcs.remove();
              const auto &c = pending.context;
              c->rpc = false;
              if (Clock::now() >= pending.until) {
                ++self->stats.late_callbacks;
                self->fail(c, "RPC_TIMEOUT " + pending.request->operation);
                return;
              }
              try {
                self->response(c, pending.request, *f.get(), pending.sent);
              } catch (const std::exception &e) {
                self->fail(c, std::string("RPC_RESPONSE ") + e.what());
              }
            }
          });
      pending.emplace(
          t, Pending{f.request_id, sent_at + std::chrono::milliseconds(250), c, q, sent_at});
      stats.rpcs.add();
    } catch (const std::exception &e) {
      c->rpc = false;
      fail(c, std::string("RPC_UNKNOWN ") + e.what());
    }
  }

  void response(const std::shared_ptr<Context> &c, Lease::Request::SharedPtr q,
                const Lease::Response &r, Clock::time_point sent_at) {
    if (q->operation == "inspect") {
      c->who.gate = r.gate_epoch;
      c->clock = r.clock_epoch;
      c->generation = r.generation;
      c->stage = Stage::WaitContext;
      auto e = event(c, Kind::ExecutionContext,
                     "GATE_CONTEXT epoch=" + r.gate_epoch + " clock=" + r.clock_epoch);
      e.id = "execution-context-" + config.owner + "-" + c->effect.attempt;
      emit(e);
      return;
    }
    if (r.gate_epoch != c->who.gate) {
      fail(c, "GATE_RESTART");
      return;
    }
    if (q->operation == "reset") {
      if (r.code == "RESET_DISARMED" && r.state == "DISARMED" && r.clock_epoch == c->clock
          && r.generation > c->generation && c->revoked && c->stage == Stage::Reset) {
        c->reset_generation = r.generation;
        c->stage = Stage::ResetDone;
        emit(event(c, Kind::Feedback, "GATE_RESET_DISARMED; no new authority"));
      } else if (r.code == "RESET_UNQUALIFIED" && r.clock_epoch == c->clock
                 && r.generation == c->generation) {
        // Gate may not yet have consumed the same fresh observer report. Retry
        // on another locally current window, using the same Gate qualification.
        c->stop_received = {};
        c->retry = Clock::now() + std::chrono::milliseconds(50);
      } else {
        fail(c, "RESET_DENIED " + r.code);
      }
      return;
    }
    if (q->operation == "challenge_begin" || q->operation == "challenge_renew") {
      if (r.code == "CHALLENGE") {
        if (c->cancelled || closing || fault || !owner_allows_motion(c->effect)) {
          c->cancelled = true;
          c->stage = Stage::Revoke;
          return;
        }
        q->operation = q->operation == "challenge_begin" ? "begin" : "renew";
        q->challenge = r.challenge;
        send(c, q);
      } else if (q->operation == "challenge_begin" && r.state == "DISARMED") {
        c->retry = Clock::now() + std::chrono::milliseconds(50);
      } else {
        fail(c, "CHALLENGE_DENIED " + r.code);
      }
      return;
    }
    if (q->operation == "begin") {
      if (r.code == "GRANTED") {
        c->has_grant = true;
        c->lease = r.lease_id;
        c->generation = r.generation;
        c->valid_until = sent_at + std::chrono::milliseconds(r.remaining_ms);
        if (c->cancelled || closing || fault || !owner_allows_motion(c->effect)) {
          c->cancelled = true;
          c->stage = Stage::Revoke;
          not_sent(c);
          return;
        }
        c->stage = Stage::WaitBind;
        auto e = event(c, Kind::ExecutionBind,
                       "GATE_GRANTED lease=" + c->lease + " seq=" + std::to_string(q->request_seq));
        e.id = "execution-bind-" + config.owner + "-" + c->effect.attempt;
        emit(e);
      } else if (r.state == "DISARMED") {
        c->retry = Clock::now() + std::chrono::milliseconds(50);
      } else {
        fail(c, "BEGIN_DENIED " + r.code);
      }
      return;
    }
    if (q->operation == "renew") {
      if (r.code != "RENEWED" || r.state != "ARMED") {
        fail(c, "RENEW_DENIED " + r.code);
        return;
      }
      c->valid_until = sent_at + std::chrono::milliseconds(r.remaining_ms);
      emit(event(c, Kind::Feedback,
                 "GATE_RENEWED lease=" + c->lease + " seq=" + std::to_string(q->request_seq)
                     + " deadline_gate_ms=" + std::to_string(r.deadline_gate_ms)));
      return;
    }
    if (q->operation == "revoke") {
      if (r.code != "REVOKED" || r.state == "ARMED") {
        c->retry = Clock::now() + std::chrono::milliseconds(100);
        return;
      }
      c->revoked = true;
      if (r.generation != c->generation || r.clock_epoch != c->clock) {
        c->stop_received = {};
        c->last_report_end = 0;
      }
      c->generation = r.generation;
      if (r.clock_epoch != c->clock) {
        c->clock = r.clock_epoch;
        emit(event(c, Kind::ExecutionClock, "GATE_CLOCK_CHANGED"));
      }
      c->revoke_ros = r.ros_ns;
      c->stage = c->reset_required ? Stage::Reset : Stage::Revoked;
      emit(event(c, Kind::RevokeAck,
                 "GATE_REVOKED lease=" + c->lease + " generation=" + std::to_string(r.generation)));
      not_sent(c);
      return;
    }
  }

  void state(const Status &s, const rclcpp::MessageInfo &info) {
    auto owner = node.lock();
    if (!owner
        || !x::publisher_matches(*owner, config.ns + "/state", "execution_gate", config.ns, info)) {
      return;
    }
    std::atomic_store(&authority, std::make_shared<const Authority>(Authority{s, Clock::now()}));
    for (auto &pair : contexts) {
      auto c = pair.second;
      if (x::from(s.identity) != c->who || (!c->lease.empty() && s.lease_id != c->lease)) {
        continue;
      }
      if (c->lease.empty() && !s.lease_id.empty() && s.allowed && s.state == "ARMED") {
        c->lease = s.lease_id;
        c->has_grant = true;
      }
      if (!c->clock.empty() && s.clock_epoch != c->clock) {
        c->clock = s.clock_epoch;
        c->revoked = false;
        c->stop_received = {};
        c->last_report_end = 0;
        auto e = event(c, Kind::ExecutionClock, "GATE_CLOCK_CHANGED");
        emit(e);
        c->cancelled = true;
        c->authorized.reset();
        c->stage = Stage::Revoke;
      }
      if (c->has_grant && !s.allowed && !c->cancelled) {
        fail(c, "GATE_INVALIDATED " + s.reason);
      }
    }
    consume_report();
  }

  bool goal_resolved(const std::shared_ptr<Context> &c) const {
    return !c->nav_sent || navigation->resolved(c->effect);
  }

  static bool current_authority(const Context &c, const std::shared_ptr<const Authority> &gate,
                                std::uint64_t generation, Clock::time_point now) {
    return gate && now - gate->received < std::chrono::milliseconds(100) && !gate->state.allowed
           && x::from(gate->state.identity) == c.who && gate->state.lease_id == c.lease
           && gate->state.clock_epoch == c.clock && gate->state.generation == generation;
  }

  static bool fresh_stop(const Context &c, const std::shared_ptr<const Authority> &gate,
                         Clock::time_point now) {
    return c.stop_received != Clock::time_point{} && now - c.stop_received < std::chrono::milliseconds(200)
           && current_authority(c, gate, c.generation, now) && gate->state.ros_ns >= c.last_report_end
           && gate->state.ros_ns - c.last_report_end < 200000000;
  }

  void report(const Report &r, const rclcpp::MessageInfo &info) {
    auto owner = node.lock();
    if (!owner
        || !x::publisher_matches(*owner, config.ns + "/stop_report", "execution_observer",
                                 config.ns, info)) {
      return;
    }
    deferred_report = ReceivedReport{r, Clock::now()};
    consume_report();
  }

  void consume_report() {
    if (!deferred_report) {
      return;
    }
    auto now = Clock::now();
    if (now - deferred_report->received >= std::chrono::milliseconds(200)) {
      deferred_report.reset();
      return;
    }

    // Match authority/identity, then source time and freshness, before forwarding Stop.
    const auto &r = deferred_report->report;
    const auto gate = std::atomic_load(&authority);
    for (auto &pair : contexts) {
      auto c = pair.second;
      if ((!config.synthetic_observations && r.reason != "WINDOW_PROVEN_BODY_POSE") || !c->revoked
          || r.verdict != "STOPPED" || r.synthetic != config.synthetic_observations
          || x::from(r.identity) != c->who || r.lease_id != c->lease || r.clock_epoch != c->clock
          || r.generation != c->generation || r.from_ros_ns < c->revoke_ros
          || r.to_ros_ns <= c->last_report_end || !current_authority(*c, gate, c->generation, now)
          || gate->state.ros_ns < r.to_ros_ns
          || gate->state.ros_ns - r.to_ros_ns >= 200000000
          || now - c->last_stop < std::chrono::milliseconds(50)) {
        continue;
      }
      Event e = event(c, Kind::Stop,
                      "D_REPORT " + r.evidence_ref + " synthetic=" + std::to_string(r.synthetic)
                          + " generation=" + std::to_string(r.generation) + " from="
                          + std::to_string(r.from_ros_ns) + " to=" + std::to_string(r.to_ros_ns));
      e.source_generation = r.generation;
      e.source_received_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        deferred_report->received.time_since_epoch())
                                        .count();
      e.continuous_zero = true;
      e.source_fresh = true;
      e.source_from_ns = r.from_ros_ns;
      e.source_to_ns = r.to_ros_ns;
      e.revoke_ros_ns = c->revoke_ros;
      e.max_source_gap_ns = r.max_gap_ns;
      e.source_samples = r.samples;
      e.drift_m = r.drift_m;
      e.yaw_drift_rad = r.yaw_drift_rad;
      e.evidence_ref = r.evidence_ref;
      // Owner converts receipt-relative lifetime; no cross-process steady subtraction.
      e.valid_until = 200;
      if (!verified_stop_evidence(e)) {
        continue;
      }
      c->last_report_end = r.to_ros_ns;
      c->last_stop = now;
      c->stop_received = deferred_report->received;
      emit(std::move(e));
      deferred_report.reset();
      break;
    }
  }

  bool remember(const std::shared_ptr<Context> &c, const Effect &e) {
    if (c->receipts.count(e.id)) {
      ++stats.duplicates;
      return false;
    }
    if (stats.effects.current >= 4096) {
      fault = true;
      // Exact gate/goal Revoke remains available even in a latched overload.
      return e.kind == EffectKind::Revoke;
    }
    c->receipts.insert(e.id);
    stats.effects.add();
    return true;
  }

  void revoke(const std::shared_ptr<Context> &c, const Effect &e) {
    c->cancelled = true;
    c->authorized.reset();
    if (!c->revoked) {
      c->stage = Stage::Revoke;
    }
    not_sent(c);
    try {
      navigation->execute(e);
    } catch (const std::exception &error) {
      // Gate revocation remains independent of the navigation mailbox.
      emit(event(c, Kind::Fatal, std::string("NAV_REVOKE_QUEUE ") + error.what()));
    }
  }

  void process(const Effect &e, const std::optional<AttemptScope> &current) {
    if (e.owner_epoch != config.owner || e.attempt.empty()) {
      ++stats.late_effects;
      return;
    }
    const bool is_current = current && current->matches(e);
    const auto it = contexts.find(e.attempt);
    if (it != contexts.end() && !same_attempt(it->second->effect, e)) {
      ++stats.late_effects;
      return;
    }

    if (e.kind == EffectKind::Send) {
      if (!is_current || fault) {
        ++stats.late_effects;
        return;
      }
      if (it != contexts.end()) {
        ++stats.duplicates;
        return;
      }
      if (contexts.size() >= 64 || stats.effects.current >= 4096) {
        fault = true;
        return;
      }
      auto c = std::make_shared<Context>();
      c->effect = e;
      c->who = {config.run, "", config.owner, e.mission, e.operation, e.attempt};
      stats.contexts.add();
      c->ordinal = stats.contexts.created;
      contexts.emplace(e.attempt, c);
      remember(c, e);
      if (closing) {
        c->cancelled = true;
        c->stage = Stage::Revoke;
        not_sent(c);
      }
      if (early_revoke && same_attempt(*early_revoke, e)) {
        if (remember(c, *early_revoke)) {
          revoke(c, *early_revoke);
        }
        early_revoke.reset();
      }
      return;
    }

    if (it == contexts.end()) {
      if (is_current && e.kind == EffectKind::Revoke) {
        if (early_revoke && early_revoke->id == e.id) {
          ++stats.duplicates;
        } else {
          early_revoke = e;
        }
      } else {
        ++stats.late_effects;
      }
      return;
    }

    const auto &c = it->second;
    if (e.kind != EffectKind::RenewLease && !remember(c, e)) {
      return;
    }
    if (e.kind == EffectKind::Revoke) {
      revoke(c, e);
    } else if (e.kind == EffectKind::ResetLease) {
      c->cancelled = true;
      c->authorized.reset();
      c->reset_required = true;
      if (c->stage != Stage::ResetDone) {
        c->stage = c->revoked ? Stage::Reset : Stage::Revoke;
      }
    } else if (!is_current || !current->motion_allowed || c->cancelled || closing || fault) {
      ++stats.late_effects;
    } else if (e.kind == EffectKind::BeginLease && c->stage == Stage::WaitContext) {
      c->stage = Stage::Begin;
    } else if (e.kind == EffectKind::SendAuthorized && c->stage == Stage::WaitBind && c->has_grant) {
      c->authorized = e;
      c->stage = Stage::ReadyToSend;
    } else if (e.kind == EffectKind::RenewLease) {
      const auto version = renew_effect_sequence(e);
      if (version <= c->last_renew_version) {
        ++stats.duplicates;
        return;
      }
      c->last_renew_version = version;
      if (c->has_grant && !c->rpc) {
        send(c, request(c, "challenge_renew"));
      }
    } else {
      ++stats.late_effects;
    }
  }

  void advance(const std::shared_ptr<Context> &c, const std::optional<AttemptScope> &current) {
    const auto now = Clock::now();
    if (c->started == Clock::time_point{}) {
      c->started = now;
    }
    const auto gate = std::atomic_load(&authority);
    const bool is_current = current && current->matches(c->effect);
    const bool motion_allowed = is_current && current->motion_allowed && !closing && !fault
                                && !c->cancelled;
    if (fault && !c->cancelled) {
      fail(c, "MAILBOX_FAULT");
    }
    if (c->authorized && motion_allowed && owner_allows_motion(c->effect)) {
      if (now + std::chrono::milliseconds(20) >= c->valid_until) {
        fail(c, "SEND_LEASE_STALE");
        not_sent(c);
      } else if (gate && gate->state.allowed && gate->state.lease_id == c->lease
                 && x::from(gate->state.identity) == c->who
                 && gate->state.clock_epoch == c->clock && gate->state.generation == c->generation
                 && now - gate->received < std::chrono::milliseconds(100)) {
        auto command = *c->authorized;
        command.kind = EffectKind::Send;
        try {
          navigation->execute(command);
          c->nav_sent = true;
          c->stage = Stage::Active;
          c->authorized.reset();
        } catch (const std::exception &error) {
          fail(c, std::string("NAV_SEND_QUEUE ") + error.what());
          not_sent(c);
        }
      }
    }
    if (c->rpc || now < c->retry) {
      return;
    }
    if (c->stage == Stage::Inspect || (c->stage == Stage::Revoke && c->who.gate.empty())) {
      send(c, request(c, "inspect"));
    } else if (c->stage == Stage::Revoke) {
      send(c, request(c, "revoke"));
    } else if (c->stage == Stage::Reset && !is_current && goal_resolved(c)
               && fresh_stop(*c, gate, now)) {
      send(c, request(c, "reset"));
    } else if (c->stage == Stage::Begin && motion_allowed && owner_allows_motion(c->effect)) {
      send(c, request(c, "challenge_begin"));
    }
    if (!c->has_grant && !c->cancelled && now - c->started > std::chrono::seconds(6)) {
      fail(c, "BEGIN_BUDGET");
    }
  }

  const char *retire(const std::shared_ptr<Context> &c) {
    if (!goal_resolved(c)) {
      return "GOAL_UNRESOLVED";
    }
    if (c->rpc) {
      return "GATE_RPC";
    }
    if (!c->revoked) {
      return "LEASE_NOT_REVOKED";
    }
    const auto gate = std::atomic_load(&authority);
    if (c->stage != Stage::ResetDone) {
      if (!fresh_stop(*c, gate, Clock::now())) {
        return "STOP_NOT_CURRENT";
      }
      return c->reset_required ? "RESET_PENDING" : "AWAIT_STORE_RELEASE";
    }
    if (!current_authority(*c, gate, c->reset_generation, Clock::now())
        || gate->state.state != "DISARMED") {
      return "RESET_STATE_NOT_CURRENT";
    }
    if (c->authorized || std::any_of(events.begin(), events.end(), [&](const Event &e) {
          return e.epoch == config.owner && e.mission_id == c->effect.mission
                 && e.operation == c->effect.operation && e.attempt == c->effect.attempt;
        })) {
      return "EXECUTION_EVENT_OR_SEND";
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (active && active->matches(c->effect)) {
      return "STORE_ACTIVE";
    }
    if (std::any_of(commands.begin(), commands.end(), [&](const Effect &e) {
          return same_attempt(e, c->effect);
        })) {
      return "EXECUTION_COMMAND";
    }
    return navigation->retire(c->effect, c->nav_sent);
  }
};

ExecutionPort::ExecutionPort(rclcpp::Node::SharedPtr node, ExecutionConfig cfg,
                             NavigationAdapter &nav, NavigationAdapter::EventSink sink)
    : p(std::make_shared<Impl>()) {
  p->config = std::move(cfg);
  p->node = node;
  p->navigation = &nav;
  p->sink = std::move(sink);
  p->client = node->create_client<Lease>(p->config.ns + "/lease");
  auto weak = std::weak_ptr<Impl>(p);
  auto qos = rclcpp::QoS(1).reliable().durability_volatile();
  p->status_sub = node->create_subscription<Status>(
      p->config.ns + "/state", qos,
      [weak](Status::ConstSharedPtr s, const rclcpp::MessageInfo &info) {
        if (auto p = weak.lock(); p && p->alive) {
          p->state(*s, info);
        }
      });
  p->report_sub = node->create_subscription<Report>(
      p->config.ns + "/stop_report", qos,
      [weak](Report::ConstSharedPtr s, const rclcpp::MessageInfo &info) {
        if (auto p = weak.lock(); p && p->alive) {
          p->report(*s, info);
        }
      });
}

ExecutionPort::~ExecutionPort() {
  stop();
}

bool ExecutionPort::faulted() const {
  return p->fault.load();
}

bool ExecutionPort::evidence_current(const Record &r, std::uint64_t generation) const {
  auto a = std::atomic_load(&p->authority);
  return a && a->state.identity.run_id == p->config.run && Clock::now() - a->received < std::chrono::milliseconds(100) && !a->state.allowed
         && a->state.identity.gate_epoch == r.gate_epoch && a->state.clock_epoch == r.clock_epoch
         && a->state.identity.owner_epoch == r.epoch
         && a->state.identity.mission_id == r.request.mission_id
         && a->state.identity.operation_id == r.operation
         && a->state.identity.attempt_id == r.attempt && a->state.generation == generation;
}

void ExecutionPort::observe_active(const std::optional<Record> &r) {
  std::lock_guard<std::mutex> lock(p->mutex);
  if (!r || r->epoch != p->config.owner || r->restart_suspended || r->attempt.empty()
      || terminal(r->state)) {
    p->active.reset();
    return;
  }
  const bool motion_allowed = r->pending.empty() && !r->goal_terminal && r->state != State::Paused
                              && (r->phase == Phase::SendPending || r->phase == Phase::Active);
  p->active = AttemptScope{r->request.mission_id, r->operation, r->attempt, motion_allowed};
}

void ExecutionPort::execute(const Effect &e) {
  std::lock_guard<std::mutex> lock(p->mutex);
  if (!p->alive || p->commands.size() >= 32 || (p->fault && e.kind != EffectKind::Revoke)) {
    p->fault = true;
    throw std::runtime_error("execution port closed/overloaded/faulted");
  }
  p->commands.push_back(e);
  p->stats.commands.add();
}

PortResources ExecutionPort::resources() const {
  std::lock_guard<std::mutex> lock(p->mutex);
  auto stats = p->stats;
  for (const auto &pair : p->contexts) {
    ++stats.retained[pair.second->retained];
  }
  return stats;
}

void ExecutionPort::tick() {
  if (!p->alive) {
    return;
  }

  // Deliver queued evidence before expiring RPCs or consuming new owner intentions.
  while (!p->events.empty()) {
    if (!p->sink(p->events.front())) {
      break;
    }
    p->events.pop_front();
    p->stats.events.remove();
  }
  for (auto it = p->pending.begin(); it != p->pending.end();) {
    if (Clock::now() >= it->second.until) {
      p->client->remove_pending_request(it->second.request_id);
      const auto &c = it->second.context;
      c->rpc = false;
      p->fail(c, "RPC_TIMEOUT " + it->second.request->operation);
      it = p->pending.erase(it);
      p->stats.rpcs.remove();
    } else {
      ++it;
    }
  }

  std::deque<Effect> batch;
  std::optional<AttemptScope> current;
  {
    std::lock_guard<std::mutex> lock(p->mutex);
    batch.swap(p->commands);
    p->stats.commands.remove(batch.size());
    current = p->active;
  }
  p->navigation->observe_active(current);
  if (p->early_revoke && (!current || !current->matches(*p->early_revoke))) {
    p->early_revoke.reset();
  }
  // Withdraw authority before considering any queued Begin, Send or Renew.
  for (const auto &e : batch) {
    if (e.kind == EffectKind::Revoke) {
      const auto it = p->contexts.find(e.attempt);
      if (it != p->contexts.end() && same_attempt(it->second->effect, e)) {
        it->second->cancelled = true;
        it->second->authorized.reset();
      }
    }
  }
  for (const auto &e : batch) {
    p->process(e, current);
  }

  auto oldest = p->contexts.end();
  for (auto it = p->contexts.begin(); it != p->contexts.end();) {
    const auto &c = it->second;
    c->retained = p->retire(c);
    if (!c->retained) {
      p->stats.effects.remove(c->receipts.size());
      p->stats.contexts.remove();
      it = p->contexts.erase(it);
    } else {
      if (oldest == p->contexts.end() || c->ordinal < oldest->second->ordinal) {
        oldest = it;
      }
      ++it;
    }
  }
  // Keep the old identity at the Gate until Reset and collection are complete.
  // An already committed successor can wait here without starting a second Goal.
  if (oldest != p->contexts.end()) {
    p->advance(oldest->second, current);
  }
}

void ExecutionPort::begin_shutdown() {
  p->closing = true;
}

void ExecutionPort::stop() {
  if (!p || !p->alive.exchange(false)) {
    return;
  }
  for (const auto &x : p->pending) {
    p->client->remove_pending_request(x.second.request_id);
  }
  p->stats.rpcs.remove(p->pending.size());
  p->pending.clear();
  p->stats.events.remove(p->events.size());
  p->events.clear();
  {
    std::lock_guard<std::mutex> lock(p->mutex);
    p->stats.commands.remove(p->commands.size());
    p->commands.clear();
  }
  p->contexts.clear();
  p->status_sub.reset();
  p->report_sub.reset();
}
} // namespace cmr::mission
