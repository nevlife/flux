// Random runs of detail::JoinSets on a virtual clock, against what a set may and must hold and
// what it counts. Every sequence follows from its number, so a failure is run again with
// FLUX_JOIN_SEED=<number>; FLUX_JOIN_RUNS sets how many follow it.
#include "flux/detail/join.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using flux::detail::JoinSets;

constexpr std::uint64_t kMs = 1'000'000;
constexpr std::uint64_t kStart = 1000 * kMs;  // the clock is never 0
constexpr std::uint64_t kPeriod = 100 * kMs;
// How long a take goes without asking whether its publisher lives (PROBE_NS).
constexpr std::uint64_t kProbe = 100 * kMs;

struct Frame
{
  std::uint64_t cycle = 0;  // which sensor period it is of, unknown to the join
  std::uint64_t key = 0;
  std::uint64_t publish_ns = 0;
};

struct Input
{
  std::vector<Frame> coming;    // by publish time
  std::size_t next = 0;         // the first of `coming` not yet published
  std::deque<Frame> ring;       // published, not taken; the oldest is lost past the depth
  std::optional<Frame> held;    // what the binding keeps for the join
  std::uint64_t taken_key = 0;  // the last one offered
  std::vector<std::pair<std::uint64_t, std::uint64_t>> dead;  // [from, to): no publisher

  [[nodiscard]] auto up(std::uint64_t now) const -> bool
  {
    return std::none_of(
      dead.begin(), dead.end(), [&](const auto & d) { return d.first <= now && now < d.second; });
  }
  [[nodiscard]] auto down_within(std::uint64_t from, std::uint64_t to) const -> bool
  {
    return std::any_of(
      dead.begin(), dead.end(), [&](const auto & d) { return d.first <= to && from < d.second; });
  }
  // Without asking, a take has noticed only a death it had the time to.
  [[nodiscard]] auto seems_up(std::uint64_t now) const -> bool
  {
    return std::none_of(dead.begin(), dead.end(), [&](const auto & d) {
      return d.first + kProbe <= now && now < d.second;
    });
  }
};

struct Plan
{
  std::vector<Input> inputs;
  std::uint64_t tolerance = 0;
  std::int64_t timeout = -1;
  std::size_t depth = 0;
  std::vector<std::pair<std::uint64_t, std::uint64_t>> busy;  // [from, to): the callback thread is
  bool restarts = false;                                      // the keys of all start over once
};

auto make_plan(std::uint64_t seed) -> Plan
{
  std::mt19937_64 g(seed);
  const auto in = [&](std::uint64_t a, std::uint64_t b) {
    return std::uniform_int_distribution<std::uint64_t>(a, b)(g);
  };
  const auto chance = [&](unsigned percent) { return in(1, 100) <= percent; };

  Plan p;
  p.inputs.resize(in(2, 5));
  const std::uint64_t jitter = chance(50) ? 0 : in(1, 20) * kMs;
  p.tolerance = jitter + (chance(50) ? 0 : in(0, 20) * kMs);
  p.timeout = chance(15) ? -1 : static_cast<std::int64_t>(in(0, 250) * kMs);
  p.depth = in(1, 6);
  p.restarts = chance(10);
  const std::uint64_t cycles = in(5, 40);
  const std::uint64_t restart_at = p.restarts ? in(2, cycles - 2) : cycles;
  const unsigned drop = chance(50) ? 0 : static_cast<unsigned>(in(1, 40));
  const unsigned late = chance(50) ? 0 : static_cast<unsigned>(in(1, 40));
  for (Input & input : p.inputs) {
    if (chance(25)) {
      const std::uint64_t from = kStart + in(0, cycles) * kPeriod + in(0, 99) * kMs;
      input.dead.emplace_back(from, from + in(1, 15) * kPeriod);
    }
    std::uint64_t last = 0;
    for (std::uint64_t c = 0; c < cycles; ++c) {
      const std::uint64_t base =
        (c < restart_at ? c + (p.restarts ? 1000 : 1) : c - restart_at + 1);
      Frame f{c, base * kPeriod + in(0, jitter), 0};
      const std::uint64_t delay = chance(late) ? in(0, 400) * kMs : in(0, 30) * kMs;
      f.publish_ns = std::max(last + 1, kStart + c * kPeriod + delay);
      if (chance(drop) || !input.up(f.publish_ns)) {
        continue;
      }
      last = f.publish_ns;
      input.coming.push_back(f);
    }
  }
  for (std::uint64_t n = chance(50) ? 0 : in(1, 4); n > 0; --n) {
    const std::uint64_t from = kStart + in(0, cycles * 100) * kMs;
    p.busy.emplace_back(from, from + in(1, 350) * kMs);
  }
  return p;
}

// Runs a plan as the executor does: a visit at each publish and at due(), later when it is busy.
class Checker
{
public:
  explicit Checker(Plan p)
  : p_(std::move(p)),
    sets_(
      p_.inputs.size(), 0, true, std::chrono::nanoseconds(p_.tolerance),
      std::chrono::nanoseconds(p_.timeout))
  {
  }

  // What went wrong first, or empty.
  auto run() -> std::string
  {
    std::uint64_t now = kStart;
    while (why_.empty()) {
      const std::uint64_t next = free_at(next_event(now));
      if (next == kNone) {
        break;
      }
      now = std::max(now, next);
      publish_until(now);
      // One pass serves the join until a visit gives nothing.
      int visits = 0;
      while (why_.empty() && visit(now)) {
        if (++visits > 1000) {
          fail(now, "the pass does not end");
        }
      }
    }
    if (why_.empty()) {
      check_end();
    }
    return why_;
  }

private:
  static constexpr std::uint64_t kNone = std::numeric_limits<std::uint64_t>::max();
  static constexpr std::uint64_t kLastChange = kStart + 80 * kPeriod;

  void fail(std::uint64_t now, const std::string & what)
  {
    if (why_.empty()) {
      why_ = "at " + std::to_string((now - kStart) / kMs) + " ms: " + what;
    }
  }

  [[nodiscard]] auto next_event(std::uint64_t now) const -> std::uint64_t
  {
    std::uint64_t at = kNone;
    for (const Input & in : p_.inputs) {
      if (in.next < in.coming.size()) {
        at = std::min(at, in.coming[in.next].publish_ns);
      }
    }
    if (sets_.due() > 0) {
      at = std::min(at, static_cast<std::uint64_t>(sets_.due()));
    }
    // A wait of more than 100 ms ends to look at the publishers again.
    const bool waiting = std::any_of(
      p_.inputs.begin(), p_.inputs.end(), [](const Input & in) { return in.held.has_value(); });
    // Past the last change of a publisher nothing new can come of it.
    return waiting && now < kLastChange ? std::min(at, now + kProbe) : at;
  }

  [[nodiscard]] auto free_at(std::uint64_t at) const -> std::uint64_t
  {
    for (bool moved = at != kNone; moved;) {
      moved = false;
      for (const auto & [from, to] : p_.busy) {
        if (from <= at && at < to) {
          at = to;
          moved = true;
        }
      }
    }
    return at;
  }

  void publish_until(std::uint64_t now)
  {
    for (Input & in : p_.inputs) {
      for (; in.next < in.coming.size() && in.coming[in.next].publish_ns <= now; ++in.next) {
        in.ring.push_back(in.coming[in.next]);
        if (in.ring.size() > p_.depth) {
          in.ring.pop_front();
        }
      }
    }
  }

  auto visit(std::uint64_t now) -> bool
  {
    sets_.fill([&](std::size_t i) {
      Input & in = p_.inputs[i];
      if (in.ring.empty()) {
        return false;
      }
      const Frame f = in.ring.front();
      in.ring.pop_front();
      in.taken_key = f.key;
      const bool kept = sets_.offer(i, f.key, f.publish_ns);
      late_ += kept ? 0 : 1;
      if (kept) {
        if (in.held) {
          fail(now, "a frame of input " + std::to_string(i) + " replaced one that waits");
        }
        in.held = f;
      } else if (
        !p_.restarts && ran_.count(f.cycle) == 0 && (ran_.empty() || f.cycle > *ran_.rbegin())) {
        fail(now, "a frame of a set that has not run was dropped as late, " + of(i, f));
      }
      return true;
    });
    if (!sets_.ready(now, [&](std::size_t i, bool probe) {
          return probe ? p_.inputs[i].up(now) : p_.inputs[i].seems_up(now);
        })) {
      check_wait(now);
      return false;
    }
    check_set(now);
    sets_.ran();
    check_counts(now);
    return true;
  }

  // Sets run and late frames are known. Whether the join saw a missing input as gone is not when
  // the set ran at its timeout and that input's publisher was down at some point of the wait: it
  // depends on when the join asked. There only bounds are checked.
  void check_counts(std::uint64_t now)
  {
    const flux_join_stats s = sets_.stats();
    if (s.sets != sets_run_ || s.late != late_ || s.no_key != 0) {
      return fail(now, "it counted another number of sets, late or keyless frames");
    }
    if (s.timed_out < timed_out_.first || s.timed_out > timed_out_.second) {
      return fail(now, "it counted a set as timed out or not, against the timeout and publishers");
    }
    if (s.without_publisher < gone_.first || s.without_publisher > gone_.second) {
      return fail(now, "it counted inputs without a publisher that could not be, or missed some");
    }
  }

  static auto of(std::size_t i, const Frame & f) -> std::string
  {
    return "input " + std::to_string(i) + " cycle " + std::to_string(f.cycle) + " key " +
           std::to_string(f.key / kMs);
  }

  void check_set(std::uint64_t now)
  {
    std::uint64_t lowest = kNone;
    std::uint64_t first_publish = kNone;
    std::set<std::uint64_t> cycles;
    for (const Input & in : p_.inputs) {
      if (in.held) {
        lowest = std::min(lowest, in.held->key);
      }
    }
    for (std::size_t i = 0; i < p_.inputs.size(); ++i) {
      Input & in = p_.inputs[i];
      const bool belongs = in.held && in.held->key - lowest <= p_.tolerance;
      if (belongs != sets_.in_set(i)) {
        return fail(
          now, "input " + std::to_string(i) + (belongs ? " was left out" : " was let in"));
      }
      if (belongs) {
        cycles.insert(in.held->cycle);
        first_publish = std::min(first_publish, in.held->publish_ns);
      }
    }
    if (cycles.size() != 1) {
      return fail(now, "a set of " + std::to_string(cycles.size()) + " cycles");
    }
    const std::uint64_t cycle = *cycles.begin();
    // While the numbers start over, a frame of the old ones can still come and run on its own.
    if (!ran_.insert(cycle).second && !p_.restarts) {
      return fail(now, "cycle " + std::to_string(cycle) + " ran twice");
    }
    if (*ran_.rbegin() != cycle && !p_.restarts) {
      return fail(now, "cycle " + std::to_string(cycle) + " ran after a later one");
    }
    const bool over =
      p_.timeout >= 0 && now >= first_publish + static_cast<std::uint64_t>(p_.timeout);
    ++sets_run_;
    bool missing = false;
    bool live_missing = false;
    for (std::size_t i = 0; i < p_.inputs.size(); ++i) {
      Input & in = p_.inputs[i];
      if (sets_.in_set(i)) {
        in.held.reset();
        continue;
      }
      const bool passed = in.held.has_value();
      const bool down = in.down_within(first_publish, now);
      if (!passed) {
        missing = true;
        live_missing = live_missing || !down;
        gone_.first += down && !over ? 1 : 0;
        gone_.second += down ? 1 : 0;
      }
      // Found without a publisher once, it is not waited for again in this set.
      if (!over && !passed && !in.down_within(first_publish, now)) {
        return fail(
          now, "cycle " + std::to_string(cycle) + " ran without input " + std::to_string(i) +
                 ", which may still come");
      }
    }
    timed_out_.first += over && live_missing ? 1 : 0;
    timed_out_.second += over && missing ? 1 : 0;
  }

  // Waiting is right only for an input that may still come, and not past the timeout.
  void check_wait(std::uint64_t now)
  {
    std::uint64_t first_publish = kNone;
    std::uint64_t lowest = kNone;
    for (const Input & in : p_.inputs) {
      lowest = in.held ? std::min(lowest, in.held->key) : lowest;
    }
    // A set asks for its missing publishers when it begins to wait.
    const bool begins = lowest != waited_for_;
    waited_for_ = lowest;
    const bool any = lowest != kNone;
    const bool missing = std::any_of(p_.inputs.begin(), p_.inputs.end(), [&](const Input & in) {
      return !in.held && (begins ? in.up(now) : in.seems_up(now));
    });
    if (!any) {
      return;
    }
    for (const Input & in : p_.inputs) {
      if (in.held && in.held->key - lowest <= p_.tolerance) {
        first_publish = std::min(first_publish, in.held->publish_ns);
      }
    }
    if (!missing) {
      return fail(now, "it waits, and no input is missing that may come");
    }
    if (p_.timeout < 0) {
      return;
    }
    const std::uint64_t end = first_publish + static_cast<std::uint64_t>(p_.timeout);
    if (now >= end) {
      return fail(now, "it waits past the timeout");
    }
    if (sets_.due() != static_cast<std::int64_t>(end)) {
      return fail(now, "it would wake at another time than the timeout's end");
    }
  }

  void check_end()
  {
    for (std::size_t i = 0; i < p_.inputs.size(); ++i) {
      const Input & in = p_.inputs[i];
      if (!in.ring.empty() && !in.held) {
        fail(kNone, "frames of input " + std::to_string(i) + " were never taken");
      }
      if (in.held && p_.timeout >= 0) {
        fail(kNone, of(i, *in.held) + " was never given");
      }
    }
  }

  Plan p_;
  JoinSets sets_;
  std::set<std::uint64_t> ran_;
  std::uint64_t waited_for_ = kNone;
  std::uint64_t sets_run_ = 0;
  std::uint64_t late_ = 0;
  // What the counts may be, at least and at most.
  std::pair<std::uint64_t, std::uint64_t> timed_out_;
  std::pair<std::uint64_t, std::uint64_t> gone_;
  std::string why_;
};

auto number(const char * name, std::uint64_t otherwise) -> std::uint64_t
{
  const char * v = std::getenv(name);
  return v != nullptr ? std::strtoull(v, nullptr, 10) : otherwise;
}

}  // namespace

TEST(JoinSets, RandomSequencesKeepTheirPromises)
{
  const std::uint64_t first = number("FLUX_JOIN_SEED", 1);
  const std::uint64_t runs = number("FLUX_JOIN_RUNS", 20000);
  int failed = 0;
  for (std::uint64_t seed = first; seed < first + runs && failed < 5; ++seed) {
    const std::string why = Checker(make_plan(seed)).run();
    if (!why.empty()) {
      ++failed;
      ADD_FAILURE() << "FLUX_JOIN_SEED=" << seed << " " << why;
    }
  }
}
