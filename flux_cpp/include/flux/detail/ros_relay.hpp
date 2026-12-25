#ifndef FLUX_DETAIL_ROS_RELAY_HPP
#define FLUX_DETAIL_ROS_RELAY_HPP

#include "flux/channel.hpp"
#include "flux/schemas.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// The relay that both flux_bridge and a publisher's ROS 2 mirror run: which QoS it offers, when
// it reads the channel, and how a frame becomes the CDR of its ROS 2 message. Free of ROS objects,
// so the Python binding runs the same rules; each caller owns its thread and its DDS publisher.
namespace flux::detail
{

struct RosRequest
{
  bool reliable = false;
  bool transient_local = false;

  void add(bool wants_reliable, bool wants_transient_local)
  {
    reliable = reliable || wants_reliable;
    transient_local = transient_local || wants_transient_local;
  }
};

// What a relay offers on the DDS side, and what its flux reader keeps for it.
struct RelayQos
{
  bool reliable = false;
  bool transient_local = false;
  std::size_t depth = 1;

  // `depth` frames wait for a DDS publish that falls behind. Transient_local starts from the newest
  // `depth` frames still in the flux publisher's ring, so a frame published before the relay
  // existed (a map published once) is relayed and kept.
  [[nodiscard]] auto flux_qos() const -> QoS
  {
    const auto d = static_cast<std::uint32_t>(depth);
    QoS q(d);
    q.replay(transient_local ? d : 0).max_borrow(1);
    return q;
  }

  [[nodiscard]] auto text() const -> std::string
  {
    return std::string(reliable ? "reliable" : "best_effort") + ", " +
           (transient_local ? "transient_local" : "volatile") + ", depth " + std::to_string(depth);
  }

  // Each policy at the stronger of the two.
  [[nodiscard]] auto with(const RelayQos & o) const -> RelayQos
  {
    return {reliable || o.reliable, transient_local || o.transient_local, depth};
  }

  [[nodiscard]] auto same(const RelayQos & o) const -> bool
  {
    return reliable == o.reliable && transient_local == o.transient_local && depth == o.depth;
  }
};

// The caller's choice: a policy left empty follows the subscribers.
struct RelayPolicy
{
  std::optional<bool> reliable;
  std::optional<bool> transient_local;
  std::size_t depth = 1;

  [[nodiscard]] auto choose(const RosRequest & r) const -> RelayQos
  {
    RelayQos q;
    q.depth = depth == 0 ? 1 : depth;
    q.transient_local = transient_local.value_or(r.transient_local);
    // Cyclone DDS and Fast DDS hand kept messages to a late joiner only over reliable.
    q.reliable = reliable.value_or(r.reliable || q.transient_local);
    return q;
  }
};

// What a relay does at each look at the ROS graph. Used by one thread.
class RelayLife
{
public:
  struct Step
  {
    // Read the channel: a ROS 2 subscriber wants the topic.
    bool attached = false;
    // Make the DDS publisher again, with qos(): its QoS cannot change once made.
    bool remake = false;
  };

  explicit RelayLife(RelayPolicy policy) : policy_(policy) {}

  // `request` is empty while no ROS 2 subscription wants the topic. The first look always makes
  // the publisher. While subscribers stay the QoS only grows, so one leaving changes nothing; the
  // first look after none were left takes what is asked then.
  auto look(const std::optional<RosRequest> & request) -> Step
  {
    const RelayQos asked = policy_.choose(request.value_or(RosRequest{}));
    Step step;
    step.attached = request.has_value();
    if (!made_) {
      made_ = true;
      qos_ = asked;
      step.remake = true;
    } else if (request) {
      const RelayQos q = idle_ ? asked : qos_.with(asked);
      step.remake = !q.same(qos_);
      qos_ = q;
    }
    idle_ = !request;
    return step;
  }

  [[nodiscard]] auto qos() const noexcept -> const RelayQos & { return qos_; }

private:
  RelayPolicy policy_;
  RelayQos qos_;
  bool made_ = false;
  bool idle_ = true;
};

// The message type a channel is relayed as. A GPU memory channel's fingerprint (gpu::fingerprint)
// relays as its type: aux and payload become one message.
struct RelayType
{
  Schemas::Type type;
  bool gpu = false;
};

// Throws Error (Status::InvalidArgument) for a fingerprint that names no installed message type
// either way.
inline auto relay_type(const Schemas & s, std::uint64_t fingerprint) -> RelayType
{
  if (s.contains(fingerprint)) {
    return {s.at(fingerprint), false};
  }
  if (s.contains_gpu(fingerprint)) {
    return {s.at_gpu(fingerprint), true};
  }
  throw Error(Status::InvalidArgument, "flux: no installed message type has this fingerprint");
}

// A publisher's own channel, for its ROS 2 mirror: a device-backed publisher of a plain type is
// refused, as its payload has no host copy to read.
inline auto relay_type(const Schemas & s, const Channel & publisher, std::uint64_t fingerprint)
  -> RelayType
{
  if (!s.contains_gpu(fingerprint) && publisher.device_backed()) {
    throw Error(Status::InvalidArgument, "flux: a device-backed publisher has no ROS 2 mirror");
  }
  return relay_type(s, fingerprint);
}

// One channel's frames as CDR, read through a Reader the caller makes for a flux QoS: a reader
// with take_blocking(timeout_ns, stop) -> Frame. The reader exists only while attached.
template <class Reader>
class RosRelay
{
public:
  using Make = std::function<std::unique_ptr<Reader>(const QoS &)>;

  RosRelay(RelayType type, Make make) : type_(type), make_(std::move(make)) {}

  [[nodiscard]] auto ros_type() const -> std::string { return type_.type.ros_type(); }
  [[nodiscard]] auto attached() const noexcept -> bool { return static_cast<bool>(reader_); }
  // Frames that did not match their schema; read from any thread.
  [[nodiscard]] auto unreadable() const noexcept -> std::uint64_t
  {
    return unreadable_.load(std::memory_order_relaxed);
  }

  // Holds no reader while detached, so a relay nobody watches holds no subscriber place. A change
  // of durability opens a new reader, so a transient_local relay starts from the ring's frames; a
  // change of reliability keeps the reader and loses no frame on the flux side.
  void follow(const RelayLife::Step & step, const RelayQos & qos)
  {
    if (!step.attached) {
      reader_.reset();
      return;
    }
    if (reader_ && qos.transient_local != reading_.transient_local) {
      reader_.reset();
    }
    reading_ = qos;
    if (!reader_) {
      reader_ = make_(qos.flux_qos());
    }
  }

  // Waits up to `timeout_ns`, or until stop(), for a frame and writes its CDR into out(n), which
  // returns n bytes to write to. The size written, or 0 for no frame, no reader, or a frame that
  // does not match its schema.
  template <class Stop, class Out>
  auto next(std::int64_t timeout_ns, Stop stop, Out out) -> std::size_t
  {
    if (!reader_) {
      return 0;
    }
    Frame frame = reader_->take_blocking(timeout_ns, stop);
    if (!frame) {
      return 0;
    }
    // Sizing and writing must read the same bytes, and a peer can still write a committed slot.
    // A frame with fields in its publisher's arena is copied with them, while it is held. The
    // view goes back before the DDS publish, so a publish that waits on a reliable reader never
    // holds back the flux publisher.
    try {
      if (type_.gpu) {
        type_.type.with_data(frame, bytes_);
      } else if (!in_arena(frame)) {
        const auto * data = static_cast<const std::uint8_t *>(frame.data());
        bytes_.assign(data, data + frame.size());
      } else {
        type_.type.inline_arena(frame, bytes_);
      }
      frame.release();
      const std::size_t n = type_.type.cdr_size(bytes_.data(), bytes_.size());
      return type_.type.write_cdr(bytes_.data(), bytes_.size(), out(n), n);
    } catch (const Error &) {
      // A frame that disagrees with its schema is a wrong message, not the end of the channel.
      unreadable_.fetch_add(1, std::memory_order_relaxed);
      return 0;
    }
  }

private:
  RelayType type_;
  Make make_;
  RelayQos reading_;
  std::unique_ptr<Reader> reader_;
  std::vector<std::uint8_t> bytes_;
  std::atomic<std::uint64_t> unreadable_{0};
};

}  // namespace flux::detail

#endif  // FLUX_DETAIL_ROS_RELAY_HPP
