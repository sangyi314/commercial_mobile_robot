// SPDX-License-Identifier: MIT
#include "cmr_mission/mission_runtime.hpp"
#include <sqlite3.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>
#include <sys/stat.h>
using namespace cmr::mission;

void ck(bool b, const char *m) {
  if (!b) {
    throw std::runtime_error(m);
  }
}

MissionRequest req() {
  return {1, "m", "a", "b", "map", "stations", 1};
}

struct Sink : Port {
  int sends = 0;
  std::vector<Effect> effects;

  void execute(const Effect &e) override {
    effects.push_back(e);
    if (e.kind == EffectKind::Send) {
      ++sends;
    }
  }
};

void sql(const std::string &path, const char *q) {
  sqlite3 *d = nullptr;
  ck(sqlite3_open(path.c_str(), &d) == 0, "open");
  char *err = nullptr;
  int rc = sqlite3_exec(d, q, nullptr, nullptr, &err);
  sqlite3_free(err);
  sqlite3_close(d);
  ck(rc == 0, "test SQL");
}

int main(int argc, char **argv) {
  try {
    if (argc != 2) {
      throw std::runtime_error("need artifact dir");
    }
    std::filesystem::create_directories(argv[1]);
    std::string path = std::string(argv[1]) + "/store.db";
    Sink sink;
    {
      Store s(path, "e", &sink);
      ck(s.submit_legacy(req()) == Admission::CreateIntent, "accept");
      ck(s.submit_legacy(req()) == Admission::Existing, "duplicate");
      auto q = req();
      q.return_station = "x";
      ck(s.submit_legacy(q) == Admission::Conflict, "conflict");
      q = req();
      q.mission_id = "new";
      ck(s.submit_legacy(q) == Admission::Busy, "busy");
      bool locked = false;
      try {
        Store other(path, "other");
      } catch (...) {
        locked = true;
      }
      ck(locked, "second owner");
      Event e;
      e.id = "prepare";
      e.kind = Kind::Prepare;
      e.mission_id = "m";
      e.epoch = "e";
      e.now_ms = 1;
      ck(s.apply(e).changed, "prepare");
      s.dispatch();
      s.dispatch();
      ck(sink.sends == 1, "dispatch once");
      ck(!s.apply(e).changed, "duplicate event");
    }
    // Databases created before the consolidation can contain any of these rows.
    sql(path, "INSERT INTO operations VALUES"
              "('m:7:1','m','m.out','m.out.0','u',1,'INTENT'),"
              "('m:8:1','m','m.out','m.out.0','u',1,'DISPATCHING'),"
              "('m:9:1','m','m.out','m.out.0','u',1,'SENT');");
    {
      Store s(path, "restart", &sink);
      auto m = *s.get_record_from_id("m");
      ck(m.state == State::Paused && m.phase == Phase::Uncertain, "paused restart");
      s.dispatch();
      ck(sink.effects.size() == 1 && sink.sends == 1, "no external replay on restart");
    }
    sql(path, "CREATE TEMP TABLE preserved(value INTEGER CHECK(value=3));"
              "INSERT INTO preserved SELECT count(*) FROM operations WHERE kind=1 AND "
              "((id IN ('m:7:1','m:8:1') AND status='UNCERTAIN') OR "
              "(id='m:9:1' AND status='SENT'));");
    auto stale = std::string(argv[1]) + "/stale.db";
    {
      Sink receiver;
      Store s(stale, "e", &receiver);
      s.submit_legacy(req());
      Event e;
      e.id = "unknown";
      e.mission_id = "absent";
      ck(s.apply(e).reason == "UNKNOWN_MISSION", "unknown input not storage fault");
      e.id = "p";
      e.mission_id = "m";
      e.epoch = "e";
      e.kind = Kind::Prepare;
      e.now_ms = 1;
      s.apply(e);
      auto m = *s.get_record_from_id("m");
      e.id = "a";
      e.operation = m.operation;
      e.attempt = m.attempt;
      e.uuid = "u";
      e.kind = Kind::Accepted;
      e.now_ms = 2;
      s.apply(e);
      s.dispatch();
      ck(receiver.sends == 0, "accepted goal suppresses stale send intent");
    }
    auto fail = std::string(argv[1]) + "/fail.db";
    {
      Store s(fail, "e");
      sql(fail,
          "CREATE TRIGGER fail BEFORE INSERT ON events BEGIN SELECT RAISE(ABORT,'controlled failure'); END;");
      bool thrown = false;
      try {
        s.submit_legacy(req());
      } catch (...) {
        thrown = true;
      }
      ck(thrown, "write abort");
    }
    {
      Store s(fail, "restart");
      ck(!s.get_record_from_id("m"), "rollback task and slot");
    }
    auto active_failure = std::string(argv[1]) + "/active-failure.db";
    {
      Sink receiver;
      Store s(active_failure, "e", &receiver);
      s.submit_legacy(req());
      Event e;
      e.id = "prepare";
      e.kind = Kind::Prepare;
      e.mission_id = "m";
      e.epoch = "e";
      e.now_ms = 1;
      auto r = s.apply(e).next;
      s.dispatch();
      e.id = "accepted";
      e.kind = Kind::Accepted;
      e.operation = r.operation;
      e.attempt = r.attempt;
      e.uuid = "accepted-goal";
      e.now_ms = 2;
      ck(s.apply(e).changed, "record Action acceptance");
      sql(active_failure,
          "CREATE TRIGGER fail BEFORE INSERT ON events BEGIN SELECT RAISE(ABORT,'controlled failure'); END;");
      e.id = "cancel";
      e.kind = Kind::Cancel;
      e.now_ms = 3;
      bool failed = false;
      try {
        s.apply(e);
      } catch (const std::runtime_error &) {
        failed = true;
      }
      ck(failed && receiver.effects.size() == 2, "storage fault must emit one emergency effect");
      const auto &emergency = receiver.effects.back();
      ck(emergency.kind == EffectKind::Revoke && emergency.id == "emergency-revoke"
             && emergency.mission == e.mission_id && emergency.operation == e.operation
             && emergency.attempt == e.attempt && emergency.uuid == e.uuid,
         "emergency Revoke must target the persisted active Goal");
    }
    sql(active_failure, "CREATE TEMP TABLE emergency(value INTEGER CHECK(value=0));"
                        "INSERT INTO emergency SELECT count(*) FROM operations WHERE kind=2;");
    auto busy = std::string(argv[1]) + "/busy.db";
    {
      Store s(busy, "e");
      sqlite3 *db = nullptr;
      ck(sqlite3_open(busy.c_str(), &db) == 0, "busy connection");
      ck(sqlite3_exec(db, "BEGIN IMMEDIATE", nullptr, nullptr, nullptr) == 0, "lock writer");
      bool failed = false;
      try {
        s.submit_legacy(req());
      } catch (...) {
        failed = true;
      }
      sqlite3_exec(db, "ROLLBACK", nullptr, nullptr, nullptr);
      sqlite3_close(db);
      ck(failed, "busy bounded failure");
    }
    {
      Store s(busy, "afterbusy");
      ck(!s.get_record_from_id("m"), "busy did not accept");
    }
    auto ro = std::string(argv[1]) + "/readonly.db";
    { Store s(ro, "e"); }
    chmod(ro.c_str(), 0444);
    bool readonly = false;
    try {
      Store s(ro, "e2");
      s.submit_legacy(req());
    } catch (...) {
      readonly = true;
    }
    chmod(ro.c_str(), 0600);
    ck(readonly, "readonly actual SQLite failure");
    auto corrupt = std::string(argv[1]) + "/corrupt.db";
    {
      std::ofstream f(corrupt);
      f << "corrupt database bytes";
    }
    bool bad = false;
    try {
      Store s(corrupt, "e");
    } catch (...) {
      bad = true;
    }
    ck(bad, "corrupt rejected");
    auto unknown = std::string(argv[1]) + "/unknown.db";
    sql(unknown, "PRAGMA user_version=99;");
    bad = false;
    try {
      Store s(unknown, "e");
    } catch (...) {
      bad = true;
    }
    ck(bad, "schema rejected");
    auto alias = std::string(argv[1]) + "/alias.db";
    std::filesystem::create_symlink(path, alias);
    bad = false;
    try {
      Store s(alias, "e");
    } catch (...) {
      bad = true;
    }
    ck(bad, "symlink rejected");
    auto runtime = std::string(argv[1]) + "/runtime.db";
    {
      Runtime rt(runtime, "e", 1);
      std::promise<void> entered, release;
      auto gate = release.get_future().share();
      auto first = rt.call([&](Store &) {
        entered.set_value();
        gate.wait();
        return 1;
      });
      entered.get_future().wait();
      auto second = rt.call([](Store &) { return 2; });
      bad = false;
      try {
        rt.call([](Store &) { return 3; });
      } catch (...) {
        bad = true;
      }
      release.set_value();
      ck(first.get() == 1 && second.get() == 2 && bad, "mailbox bounded drains");
      rt.close();
      bad = false;
      try {
        rt.call([](Store &) { return 0; });
      } catch (...) {
        bad = true;
      }
      ck(bad, "closed rejects");
    }
    std::cout << "PASS SQLite transactions recovery ownership mailbox\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
