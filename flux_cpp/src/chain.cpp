#include "flux/chain.hpp"

#include <stdexcept>
#include <utility>

namespace flux
{

auto Step::input(std::size_t i) const -> const Input &
{
  return chain_->stages_[stage_].inputs.at(i);
}

auto Step::reads(std::size_t edge) const -> const std::vector<Input> &
{
  return chain_->stages_[stage_].reads.at(edge).view;
}

auto Step::stamp() const noexcept -> std::uint64_t
{
  return chain_->root_in_.stamp_ns;
}

auto Step::out(std::size_t nbytes) -> void *
{
  Chain::Stage & st = chain_->stages_[stage_];
  if (st.out == nullptr) {
    return nullptr;
  }
  if (!st.loan) {
    st.loan = st.out->loan();
    if (!st.loan) {
      ++chain_->stats_.outputs_dropped;
      return nullptr;
    }
  }
  if (nbytes > st.loan.capacity()) {
    st.loan.abort();
    ++chain_->stats_.outputs_dropped;
    return nullptr;
  }
  st.loan_bytes = nbytes;
  return st.loan.data();
}

Chain::Chain(Subscription & root, ChainOptions options) : root_(root), options_(std::move(options))
{
  if (root_.has_callback()) {
    throw Error(Status::InvalidArgument, "flux: a chain's root has no callback of its own");
  }
}

auto Chain::stage(std::string name, std::vector<Subscription *> triggers, Publisher * out, Fn fn)
  -> int
{
  Stage st;
  st.name = std::move(name);
  st.out = out;
  st.fn = std::move(fn);
  for (Subscription * t : triggers) {
    int from = t == &root_ ? kRoot : -2;
    for (std::size_t i = 0; from == -2 && i < stages_.size(); ++i) {
      if (stages_[i].out != nullptr && stages_[i].out->signpost_name() == t->signpost_name()) {
        from = static_cast<int>(i);
      }
    }
    if (from == -2) {
      throw Error(
        Status::InvalidArgument, "flux: stage " + st.name + ": " + t->topic_name() +
                                   " is neither the root nor an earlier stage's output; read() it");
    }
    if (from != kRoot && t->has_callback()) {
      throw Error(
        Status::InvalidArgument, "flux: stage " + st.name + ": " + t->topic_name() +
                                   " has a callback; the chain takes its frames");
    }
    st.from.push_back(from);
  }
  st.triggers = std::move(triggers);
  st.taken.reserve(st.triggers.size());
  st.inputs.reserve(st.triggers.size());
  stages_.push_back(std::move(st));
  return static_cast<int>(stages_.size() - 1);
}

auto Chain::read(int stage, Subscription & sub, ReadOptions options) -> std::size_t
{
  Stage & st = stages_.at(static_cast<std::size_t>(stage));
  if (sub.has_callback()) {
    throw Error(
      Status::InvalidArgument,
      "flux: stage " + st.name + ": " + sub.topic_name() + " has a callback; the chain reads it");
  }
  if (options.keep == Keep::Latest) {
    options.depth = 1;
  }
  // A drain holds the newest frame while it takes the next one.
  if (options.depth == 0 || options.depth + 1 > sub.qos().max_borrow()) {
    throw Error(
      Status::InvalidArgument, "flux: stage " + st.name + ": depth " +
                                 std::to_string(options.depth) + " needs max_borrow above it on " +
                                 sub.topic_name());
  }
  Read r{&sub, options, {}, {}};
  r.held.reserve(options.depth + 1);
  r.view.reserve(options.depth);
  st.reads.push_back(std::move(r));
  return st.reads.size() - 1;
}

auto Chain::stage_stats(int stage) const -> const StageStats &
{
  return stages_.at(static_cast<std::size_t>(stage)).stats;
}

auto Chain::stage_name(int stage) const -> const std::string &
{
  return stages_.at(static_cast<std::size_t>(stage)).name;
}

auto Chain::stamp_of(const Frame & f) const -> std::uint64_t
{
  return options_.stamp ? options_.stamp(f) : f.publish_ns();
}

auto Chain::attach() -> bool
{
  return source().attach();
}

auto Chain::channel() const -> const detail::Channel *
{
  return source().channel();
}

auto Chain::watch() const -> const detail::Watch *
{
  return source().watch();
}

auto Chain::endpoint() const -> const void *
{
  return source().endpoint();
}

auto Chain::deliver_one() -> bool
{
  if (options_.mode == ChainMode::Let) {
    return false;
  }
  Frame f = root_.take();
  if (!f) {
    return false;
  }
  if (options_.root == Keep::Latest) {
    while (Frame g = root_.take()) {
      f = std::move(g);
      ++stats_.root_skipped;
    }
  }
  run(f);
  return true;
}

auto Chain::tick() -> bool
{
  for (std::size_t i = 0; i < stages_.size(); ++i) {
    if (stages_[i].loan) {
      (void)publish(i);
    }
  }
  Frame f = root_.take();
  if (!f) {
    ++stats_.idle_ticks;
    return false;
  }
  while (Frame g = root_.take()) {
    f = std::move(g);
    ++stats_.root_skipped;
  }
  run(f);
  return true;
}

auto Chain::publish(std::size_t i) -> bool
{
  Stage & st = stages_[i];
  if (st.loan.commit(st.loan_bytes) != Published::Ok) {
    ++stats_.outputs_dropped;
    return false;
  }
  if (options_.on_commit) {
    options_.on_commit(static_cast<int>(i));
  }
  return true;
}

void Chain::refresh(Read & r)
{
  r.view.clear();
  switch (r.options.keep) {
    case Keep::Latest:
      while (Frame f = r.sub->take()) {
        r.held.clear();
        r.held.push_back(std::move(f));
      }
      break;
    case Keep::Queue:
      r.held.clear();
      [[fallthrough]];
    case Keep::ByStamp:
      while (Frame f = r.sub->take()) {
        if (r.held.size() == r.options.depth) {
          r.held.erase(r.held.begin());
        }
        r.held.push_back(std::move(f));
      }
      break;
  }
  if (r.options.keep == Keep::ByStamp) {
    const Frame * pick = nullptr;
    for (const Frame & f : r.held) {
      if (stamp_of(f) <= root_in_.stamp_ns) {
        pick = &f;
      }
    }
    if (pick != nullptr) {
      r.view.push_back({pick->data(), pick->size(), stamp_of(*pick)});
    }
    return;
  }
  for (const Frame & f : r.held) {
    r.view.push_back({f.data(), f.size(), stamp_of(f)});
  }
}

auto Chain::gather(Stage & st) -> bool
{
  for (std::size_t k = 0; k < st.triggers.size(); ++k) {
    const int from = st.from[k];
    if (from == kRoot) {
      st.inputs.push_back(root_in_);
      continue;
    }
    const Stage & up = stages_[static_cast<std::size_t>(from)];
    if (!up.produced) {
      return false;
    }
    if (options_.mode == ChainMode::Let) {
      st.inputs.push_back(up.output);
      continue;
    }
    // The frame the upstream stage just published; an older one left by a skipped activation is
    // passed over.
    Frame newest;
    while (Frame f = st.triggers[k]->take()) {
      newest = std::move(f);
    }
    if (!newest) {
      return false;
    }
    st.inputs.push_back({newest.data(), newest.size(), stamp_of(newest)});
    st.taken.push_back(std::move(newest));
  }
  for (Read & r : st.reads) {
    refresh(r);
    if (r.options.required && r.view.empty()) {
      return false;
    }
  }
  return true;
}

void Chain::drop_activation()
{
  for (Stage & st : stages_) {
    st.loan.abort();
    st.taken.clear();
    st.inputs.clear();
    st.produced = false;
  }
}

void Chain::run(const Frame & root)
{
  ++stats_.activations;
  root_in_ = {root.data(), root.size(), stamp_of(root)};
  for (std::size_t i = 0; i < stages_.size(); ++i) {
    Stage & st = stages_[i];
    st.produced = false;
    st.inputs.clear();
    if (!gather(st)) {
      ++st.stats.skipped;
      ++stats_.stage_skipped;
      continue;
    }
    Step step(*this, i);
    try {
      st.fn(step);
    } catch (...) {
      ++st.stats.failed;
      ++stats_.stage_failed;
      st.loan.abort();
      if (options_.on_throw == OnThrow::Propagate) {
        drop_activation();
        throw;
      }
      continue;
    }
    ++st.stats.runs;
    if (st.out == nullptr) {
      st.produced = true;
    } else if (st.loan) {
      if (options_.mode == ChainMode::Let) {
        st.output = {st.loan.data(), st.loan_bytes, root_in_.stamp_ns};
        st.produced = true;
      } else {
        st.produced = publish(i);
      }
    }
  }
  for (Stage & st : stages_) {
    st.taken.clear();
    for (Read & r : st.reads) {
      if (r.options.keep == Keep::Queue) {
        r.held.clear();
        r.view.clear();
      }
    }
  }
}

}  // namespace flux
