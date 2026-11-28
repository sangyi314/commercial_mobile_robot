// SPDX-License-Identifier: MIT
#include "cmr_mission/nav2_adapter.hpp"
#include "cmr_mission/action_correlation.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <mutex>
#include <deque>
#include <set>
#include <map>
#include <iomanip>
#include <sstream>
#include <atomic>
#include <iostream>

namespace cmr::mission {
namespace {
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using NavClient = rclcpp_action::Client<NavigateToPose>;
using NavGoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using Clock = std::chrono::steady_clock;

std::string uuid(const rclcpp_action::GoalUUID &id) {
  std::ostringstream s;
  for (auto c : id) {
    s << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(c);
  }
  return s.str();
}
} // namespace

struct NavigationAdapter::Impl : std::enable_shared_from_this<NavigationAdapter::Impl> {
  struct Goal {
    Effect effect;
    NavGoalHandle::SharedPtr handle;
    std::string uuid;
    std::string pending_revoke_uuid;
    Clock::time_point created{Clock::now()};
    Clock::time_point sent{};
    Clock::time_point cancel_time{};
    bool dispatched{false};
    bool accepted{false};
    bool terminal{false};
    bool cancel_pending{false};
    bool cancel_sent{false};
    bool timed_out{false};
    bool cancel_timeout{false};
    bool cancel_ack{false};
    bool collection_timeout{false};
    std::unique_ptr<ActionCorrelation> correlation;
  };

  rclcpp::Node::WeakPtr node;
  NavClient::SharedPtr client;
  AdapterConfig config;
  EventSink sink;
  std::mutex mutex;
  std::deque<Effect> commands;
  std::map<std::string, std::shared_ptr<Goal>> goals;
  std::set<std::string> effects;
  std::deque<Event> critical;
  std::atomic<bool> fault{false};
  std::atomic<bool> alive{true};
  std::uint64_t seq{0};
  std::uint64_t feedback_dropped{0};
  bool closing{false};

  Event make_event(const std::shared_ptr<Goal> &g, Kind kind, std::string detail) {
    Event e;
    e.id = "ros-" + config.epoch + "-" + std::to_string(++seq);
    e.mission_id = g->effect.mission;
    e.epoch = config.epoch;
    e.operation = g->effect.operation;
    e.attempt = g->effect.attempt;
    e.uuid = g->uuid;
    e.kind = kind;
    e.detail = std::move(detail);
    return e;
  }

  void emit(Event e, bool important = true) {
    if (!alive) {
      return;
    }
    std::cout << "CALLBACK " << e.id << " kind=" << static_cast<int>(e.kind) << " uuid=" << e.uuid
              << " " << e.detail << std::endl;
    if (important) {
      if (critical.size() >= 64) {
        fault = true;
        std::cerr << "CRITICAL_EVENT_OVERFLOW locked; new sends prohibited\n";
        return;
      }
      critical.push_back(std::move(e));
    } else if (!critical.empty() || !sink(std::move(e))) {
      ++feedback_dropped;
    }
  }

  void correlated(const std::shared_ptr<Goal> &g, Event e) {
    // Acceptance is emitted before any terminal callback buffered by ActionCorrelation.
    auto ready = g->correlation->push(std::move(e));
    if (g->correlation->fault) {
      fault = true;
      emit(make_event(g, Kind::Fatal, "CORRELATION_FAULT"));
      return;
    }
    for (auto &r : ready) {
      if (r.kind == Kind::Succeeded || r.kind == Kind::Aborted || r.kind == Kind::CanceledResult) {
        g->terminal = true;
      }
      emit(r);
    }
  }

  void expire_before_callback(const std::shared_ptr<Goal> &g, bool acceptance) {
    if (g->timed_out || g->terminal || !g->dispatched) {
      return;
    }
    const auto elapsed =
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - g->sent).count();
    if ((acceptance && !g->accepted && deadline_elapsed(elapsed, config.accept_ms))
        || deadline_elapsed(elapsed, config.execute_ms)) {
      g->timed_out = true;
      g->cancel_pending = true;
      emit(make_event(g, Kind::Fatal, acceptance ? "LATE_ACCEPT_TIMEOUT" : "LATE_EXECUTION_TIMEOUT"));
    }
  }

  void cancel(const std::shared_ptr<Goal> &g) {
    g->cancel_pending = true;
    if (!g->handle || g->terminal || g->cancel_sent) {
      return;
    }
    g->cancel_sent = true;
    g->cancel_time = Clock::now();
    auto weak = weak_from_this();
    try {
      client->async_cancel_goal(g->handle, [weak, g](NavClient::CancelResponse::SharedPtr response) {
        if (auto self = weak.lock(); self && self->alive) {
          g->cancel_ack = true;
          self->emit(
              self->make_event(g, Kind::CancelAck,
                          "CANCEL_RESPONSE code=" + std::to_string(response->return_code)
                              + " count=" + std::to_string(response->goals_canceling.size())));
        }
      });
    } catch (const std::exception &e) {
      emit(make_event(g, Kind::Fatal, std::string("CANCEL_UNKNOWN ") + e.what()));
    }
  }

  bool check_revoke_uuid(const std::shared_ptr<Goal> &g, const std::string &requested,
                         const std::string &known) {
    if (requested.empty() || known.empty() || requested == known) {
      return true;
    }
    fault = true;
    emit(make_event(g, Kind::Fatal, "REVOKE_UUID_CONFLICT requested=" + requested
                                        + " known=" + known));
    return false;
  }

  void revoke(const std::shared_ptr<Goal> &g, const Effect &effect) {
    if (effect.mission != g->effect.mission || effect.operation != g->effect.operation) {
      fault = true;
      emit(make_event(g, Kind::Fatal, "REVOKE_SCOPE_CONFLICT"));
      return;
    }
    const auto &known_uuid = g->uuid.empty() ? g->pending_revoke_uuid : g->uuid;
    if (!check_revoke_uuid(g, effect.uuid, known_uuid) || g->terminal) {
      return;
    }
    if (!g->dispatched) {
      g->terminal = true;
      emit(make_event(g, Kind::Rejected, "NOT_SENT REVOKED"));
      return;
    }
    if (!g->handle && !effect.uuid.empty()) {
      g->pending_revoke_uuid = effect.uuid;
    }
    cancel(g);
  }
};

NavigationAdapter::NavigationAdapter(rclcpp::Node::SharedPtr node, AdapterConfig config,
                                     EventSink sink)
    : p(std::make_shared<Impl>()) {
  if ((config.use_standard_nav2_endpoint ? (config.action != "/navigate_to_pose" || !getenv("ROS_DOMAIN_ID")
                            || std::string(getenv("ROS_DOMAIN_ID")) != "71")
                         : config.action.rfind("/cmr_test/", 0) != 0)
      || config.epoch.empty() || config.readiness_ms <= 0 || config.accept_ms <= 0
      || config.execute_ms <= 0 || config.cancel_ms <= 0 || config.collect_ms <= 0) {
    throw std::runtime_error("invalid adapter config");
  }
  p->node = node;
  p->config = std::move(config);
  p->sink = std::move(sink);
  p->client = rclcpp_action::create_client<NavigateToPose>(node, p->config.action);
}

NavigationAdapter::~NavigationAdapter() {
  finalize_shutdown();
}

void NavigationAdapter::execute(const Effect &e) {
  std::lock_guard<std::mutex> lock(p->mutex);
  if (!p->alive || (p->fault && e.kind != EffectKind::Revoke)) {
    throw std::runtime_error("adapter disarmed");
  }
  if (p->commands.size() >= 32) {
    p->fault = true;
    throw std::runtime_error("adapter command overflow");
  }
  p->commands.push_back(e);
}

bool NavigationAdapter::faulted() const {
  return p->fault;
}

bool NavigationAdapter::ready() const {
  return p->alive && p->client->action_server_is_ready();
}

void NavigationAdapter::begin_shutdown() {
  p->closing = true;
}

void NavigationAdapter::finalize_shutdown() {
  if (!p || !p->alive.exchange(false)) {
    return;
  }

  for (auto &pair : p->goals) {
    if (pair.second->handle) {
      p->client->stop_callbacks(pair.second->handle);
    }
  }
  p->critical.clear();
  std::cout << "ADAPTER_CLOSED feedback_dropped=" << p->feedback_dropped << std::endl;
}

void NavigationAdapter::tick() {
  if (!p->alive) {
    return;
  }
  auto node = p->node.lock();
  if (!node) {
    return;
  }

  // Drain critical callbacks before consuming the persisted owner intentions.
  while (!p->critical.empty()) {
    if (!p->sink(p->critical.front())) {
      break;
    }
    p->critical.pop_front();
  }
  std::deque<Effect> commands;
  {
    std::lock_guard<std::mutex> lock(p->mutex);
    commands.swap(p->commands);
  }
  for (const auto &effect : commands) {
    if (!p->effects.insert(effect.id).second) {
      continue;
    }
    if (effect.kind == EffectKind::Send) {
      if (p->fault) {
        continue;
      }
      for (const auto &pair : p->goals) {
        if (!pair.second->terminal) {
          p->fault = true;
          throw std::runtime_error("second unresolved adapter goal");
        }
      }
      if (p->goals.size() >= 8) {
        for (auto it = p->goals.begin(); it != p->goals.end();) {
          if (it->second->terminal) {
            it = p->goals.erase(it);
          } else {
            ++it;
          }
        }
      }
      auto g = std::make_shared<Impl::Goal>();
      g->effect = effect;
      g->correlation = std::make_unique<ActionCorrelation>(p->config.epoch, effect);
      p->goals[effect.attempt] = g;
    } else if (effect.kind == EffectKind::Revoke) {
      const auto found = p->goals.find(effect.attempt);
      if (found != p->goals.end()) {
        p->revoke(found->second, effect);
      }
    }
  }

  // Each unresolved Goal retains its own readiness, execution, and cancel timers.
  for (auto &pair : p->goals) {
    auto g = pair.second;
    if (g->terminal) {
      continue;
    }
    auto now = Clock::now();
    auto age = [&](Clock::time_point t) {
      return std::chrono::duration_cast<std::chrono::milliseconds>(now - t).count();
    };
    if (!g->dispatched) {
      if (p->closing || p->fault) {
        g->terminal = true;
        p->emit(p->make_event(g, Kind::Rejected, p->closing ? "NOT_SENT SHUTDOWN"
                                                            : "NOT_SENT ADAPTER_FAULT"));
        continue;
      }
      if (p->client->action_server_is_ready()) {
        std::size_t providers = 0;
        const auto send_goal_service = p->config.action + "/_action/send_goal";
        auto graph = node->get_node_graph_interface();
        for (const auto &[name, ns] : graph->get_node_names_and_namespaces()) {
          const auto services = graph->get_service_names_and_types_by_node(name, ns);
          if (services.count(send_goal_service)) {
            ++providers;
          }
        }
        if (providers > 1) {
          g->terminal = true;
          p->fault = true;
          p->emit(p->make_event(g, Kind::Rejected,
                           "ISOLATION_EXTRA_SERVER count=" + std::to_string(providers)));
          continue;
        }

        // Construct and validate the frozen target before marking the Goal dispatched.
        NavigateToPose::Goal nav_goal;
        try {
          const auto payload = strict_json(g->effect.navigation_payload);
          const auto target = payload.at("target");
          checked_pose(target);
          const auto bt = payload.at("bt");
          if (file_sha256(bt.at("path")) != bt.at("sha256")) {
            throw std::runtime_error("BT resource changed");
          }
          nav_goal.pose.header.frame_id = target.at("frame");
          nav_goal.pose.pose.position.x = target.at("position").at("x");
          nav_goal.pose.pose.position.y = target.at("position").at("y");
          nav_goal.pose.pose.position.z = 0;
          nav_goal.pose.pose.orientation.x = 0;
          nav_goal.pose.pose.orientation.y = 0;
          nav_goal.pose.pose.orientation.z = target.at("orientation").at("z");
          nav_goal.pose.pose.orientation.w = target.at("orientation").at("w");
          nav_goal.behavior_tree = bt.at("path");
        } catch (const std::exception &error) {
          g->terminal = true;
          p->emit(
              p->make_event(g, Kind::Rejected, std::string("NOT_SENT TARGET_INVALID ") + error.what()));
          continue;
        }
        g->dispatched = true;
        g->sent = now;
        nav_goal.pose.header.stamp = rclcpp::Time(p->config.source_now_ns ? p->config.source_now_ns()
                                                                      : node->now().nanoseconds());
        std::cout << "NAV_DISPATCH "
                  << Json{{"mission", g->effect.mission},
                          {"operation", g->effect.operation},
                          {"attempt", g->effect.attempt},
                          {"effect", g->effect.id},
                          {"target_x", nav_goal.pose.pose.position.x},
                          {"target_y", nav_goal.pose.pose.position.y},
                          {"quaternion_z", nav_goal.pose.pose.orientation.z},
                          {"quaternion_w", nav_goal.pose.pose.orientation.w},
                          {"bt", nav_goal.behavior_tree}}
                         .dump()
                  << std::endl;
        auto weak = std::weak_ptr<Impl>(p);
        NavClient::SendGoalOptions opts;

        // Callback correlation keeps Action identity and event ordering separate from the FSM.
        opts.goal_response_callback = [weak, g](NavGoalHandle::SharedPtr handle) {
          if (auto self = weak.lock(); self && self->alive) {
            self->expire_before_callback(g, true);
            if (!handle) {
              g->terminal = true;
              self->emit(self->make_event(g, Kind::Rejected, "ACTION_REJECTED"));
              return;
            }
            g->handle = handle;
            g->uuid = uuid(handle->get_goal_id());
            g->accepted = true;
            self->correlated(g, self->make_event(g, Kind::Accepted, "ACTION_ACCEPTED"));
            const bool revoke_matches = self->check_revoke_uuid(g, g->pending_revoke_uuid, g->uuid);
            g->pending_revoke_uuid.clear();
            // An independent timeout still cancels the actual accepted Goal.
            if (g->cancel_pending && (revoke_matches || g->timed_out)) {
              self->cancel(g);
            }
          }
        };
        opts.feedback_callback = [weak, g](NavGoalHandle::SharedPtr handle,
                                           std::shared_ptr<const NavigateToPose::Feedback> feedback) {
          if (auto self = weak.lock(); self && self->alive) {
            if (!g->accepted || uuid(handle->get_goal_id()) != g->uuid) {
              return;
            }
            self->emit(
                self->make_event(g, Kind::Feedback,
                            "FEEDBACK remaining=" + std::to_string(feedback->distance_remaining)
                                + " internal_recoveries="
                                + std::to_string(feedback->number_of_recoveries)),
                false);
          }
        };
        opts.result_callback = [weak, g](const NavGoalHandle::WrappedResult &result) {
          if (auto self = weak.lock(); self && self->alive) {
            self->expire_before_callback(g, false);
            const auto id = uuid(result.goal_id);
            if (!g->uuid.empty() && id != g->uuid) {
              self->emit(
                  self->make_event(g, g->terminal ? Kind::Feedback : Kind::Fatal, "UUID_CONFLICT"));
              return;
            }
            Kind kind = Kind::Fatal;
            switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
              kind = Kind::Succeeded;
              break;
            case rclcpp_action::ResultCode::ABORTED:
              kind = Kind::Aborted;
              break;
            case rclcpp_action::ResultCode::CANCELED:
              kind = Kind::CanceledResult;
              break;
            default:
              break;
            }
            auto e = self->make_event(
                g, kind, "ACTION_RESULT code=" + std::to_string(static_cast<int>(result.code)));
            e.uuid = id;
            if (auto node = self->node.lock()) {
              e.source_to_ns = self->config.source_now_ns ? self->config.source_now_ns()
                                                          : node->now().nanoseconds();
            }
            self->correlated(g, std::move(e));
          }
        };
        std::cout << "SEND_CALL " << g->effect.id << std::endl;
        try {
          p->client->async_send_goal(nav_goal, opts);
        } catch (const std::exception &ex) {
          g->timed_out = true;
          p->emit(p->make_event(g, Kind::Fatal, std::string("SEND_UNKNOWN ") + ex.what()));
        }
      } else if (age(g->created) >= p->config.readiness_ms) {
        g->terminal = true;
        p->emit(p->make_event(g, Kind::Rejected, "NOT_SENT READINESS_TIMEOUT"));
      }
    } else if (!g->timed_out
               && ((!g->accepted && age(g->sent) >= p->config.accept_ms)
                   || (g->accepted && age(g->sent) >= p->config.execute_ms))) {
      g->timed_out = true;
      g->cancel_pending = true;
      p->emit(p->make_event(g, Kind::Fatal, g->accepted ? "EXECUTION_TIMEOUT" : "ACCEPT_TIMEOUT"));
      p->cancel(g);
    }
    if (g->cancel_sent && !g->cancel_ack && !g->cancel_timeout
        && age(g->cancel_time) >= p->config.cancel_ms) {
      g->cancel_timeout = true;
      p->emit(p->make_event(g, Kind::Fatal, "CANCEL_ACK_TIMEOUT"));
    }
    if (g->cancel_sent && !g->collection_timeout && age(g->cancel_time) >= p->config.collect_ms) {
      g->collection_timeout = true;
      p->emit(p->make_event(g, Kind::Fatal, "TERMINAL_COLLECTION_TIMEOUT"));
    }
  }
}
} // namespace cmr::mission
