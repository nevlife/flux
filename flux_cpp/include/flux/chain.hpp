#ifndef FLUX_CHAIN_HPP
#define FLUX_CHAIN_HPP

#include "flux/channel.hpp"
#include "flux/detail/executor.hpp"
#include "flux/publisher.hpp"
#include "flux/subscription.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace flux
{

// Experimental. A taken frame, or in LET an earlier stage's unpublished output; valid in the stage.
struct Input
{
  const void * data = nullptr;
  std::size_t size = 0;
  std::uint64_t stamp_ns = 0;
  explicit operator bool() const noexcept { return data != nullptr; }
};

// What a read-only input holds: the newest frame; the frames since the last activation (at most
// `depth`); or, of the last `depth`, the newest stamped at or before the root frame.
enum class Keep : std::int32_t { Latest, Queue, ByStamp };

// Arrival: a root frame runs the stages, each output published as its stage returns. Let: tick()
// publishes the last tick's outputs, then runs the stages on the newest root frame.
enum class ChainMode : std::int32_t { Arrival, Let };

// Propagate: unpublished outputs are dropped and the exception leaves the call. SkipDependents:
// counted, and the stages that depend on the thrower skip the activation.
enum class OnThrow : std::int32_t { Propagate, SkipDependents };

struct ReadOptions
{
  Keep keep = Keep::Latest;
  std::uint32_t depth = 1;  // below the subscription's max_borrow
  // An empty read skips the stage.
  bool required = false;
};

struct ChainOptions
{
  ChainMode mode = ChainMode::Arrival;
  // Arrival: Queue runs once per root frame, Latest on the newest only. LET reads the newest.
  Keep root = Keep::Queue;
  OnThrow on_throw = OnThrow::Propagate;
  // publish_ns when empty.
  std::function<std::uint64_t(const Frame &)> stamp;
  // Right after each output is published.
  std::function<void(int stage)> on_commit;
};

struct ChainStats
{
  std::uint64_t activations = 0;
  std::uint64_t root_skipped = 0;
  std::uint64_t idle_ticks = 0;
  std::uint64_t stage_skipped = 0;
  std::uint64_t stage_failed = 0;
  // Backpressure, a size past the slot, or a refused commit.
  std::uint64_t outputs_dropped = 0;
};

struct StageStats
{
  std::uint64_t runs = 0;
  std::uint64_t skipped = 0;
  std::uint64_t failed = 0;
};

class Chain;

// One stage in one activation. input(i) is the i-th trigger, reads(edge) what read() numbered.
class Step
{
public:
  [[nodiscard]] auto input(std::size_t i = 0) const -> const Input &;
  [[nodiscard]] auto reads(std::size_t edge) const -> const std::vector<Input> &;
  // The root frame's.
  [[nodiscard]] auto stamp() const noexcept -> std::uint64_t;
  // Written in place; the chain publishes it. Null without a publisher, past the slot, or under
  // backpressure.
  auto out(std::size_t nbytes) -> void *;

private:
  friend class Chain;
  Step(Chain & chain, std::size_t stage) : chain_(&chain), stage_(stage) {}
  Chain * chain_;
  std::size_t stage_;
};

// Stages run in the order added, on one thread: a trigger is the root or an earlier stage's output,
// so that order is topological and no stage waits for a wake-up of its own. Arrival: add it to an
// executor. Let: tick() once a period. Its subscriptions have no callback and no other server;
// they and the publishers outlive it. One thread at a time.
class Chain : public detail::Source
{
public:
  using Fn = std::function<void(Step &)>;

  explicit Chain(Subscription & root, ChainOptions options = {});
  Chain(const Chain &) = delete;
  auto operator=(const Chain &) -> Chain & = delete;
  Chain(Chain &&) = delete;
  auto operator=(Chain &&) -> Chain & = delete;
  ~Chain() override = default;

  // Any other trigger than the root or an earlier `out` throws Error (InvalidArgument).
  auto stage(std::string name, std::vector<Subscription *> triggers, Publisher * out, Fn fn) -> int;
  auto read(int stage, Subscription & sub, ReadOptions options = {}) -> std::size_t;

  // False when there was no new root frame.
  auto tick() -> bool;

  [[nodiscard]] auto stats() const noexcept -> const ChainStats & { return stats_; }
  [[nodiscard]] auto stage_stats(int stage) const -> const StageStats &;
  [[nodiscard]] auto stage_name(int stage) const -> const std::string &;

  // detail::Source. A LET chain never delivers.
  auto attach() -> bool override;
  auto deliver_one() -> bool override;
  [[nodiscard]] auto channel() const -> const detail::Channel * override;
  [[nodiscard]] auto watch() const -> const detail::Watch * override;
  [[nodiscard]] auto endpoint() const -> const void * override;

private:
  friend class Step;
  static constexpr int kRoot = -1;

  struct Read
  {
    Subscription * sub;
    ReadOptions options;
    std::vector<Frame> held;
    std::vector<Input> view;
  };
  struct Stage
  {
    std::string name;
    std::vector<Subscription *> triggers;
    // Per trigger: kRoot or the stage whose output it is.
    std::vector<int> from;
    Publisher * out = nullptr;
    Fn fn;
    std::vector<Read> reads;
    StageStats stats;
    std::vector<Frame> taken;
    std::vector<Input> inputs;
    Loan loan;
    std::size_t loan_bytes = 0;
    bool produced = false;
    Input output;
  };

  [[nodiscard]] auto stamp_of(const Frame & f) const -> std::uint64_t;
  auto source() -> Source & { return root_; }
  [[nodiscard]] auto source() const -> const Source & { return root_; }
  void run(const Frame & root);
  auto gather(Stage & st) -> bool;
  void refresh(Read & r);
  auto publish(std::size_t i) -> bool;
  void drop_activation();

  Subscription & root_;
  ChainOptions options_;
  std::vector<Stage> stages_;
  ChainStats stats_;
  Input root_in_;
};

}  // namespace flux

#endif  // FLUX_CHAIN_HPP
