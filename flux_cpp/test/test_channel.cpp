// Qt defines `forever`, and a Qt header often comes first.
#define forever for (;;)
#include "flux/detail/subscriber.hpp"
#undef forever

#include "flux/channel.hpp"
#include "flux/detail/manifest.hpp"
#include "flux/topics.hpp"

#include <dlfcn.h>
#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <thread>
#include <utility>

// Runs once, at the next refused flux_channel_attach_status call from libflux_cpp, which comes
// here first: between the take whose re-attach was refused and the refusal.
auto in_take_refusal_window() -> std::function<void()> &
{
  static std::function<void()> f;
  return f;
}

extern "C" auto flux_channel_attach_status(flux_channel * ch) -> flux_status
{
  using Real = flux_status (*)(flux_channel *);
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): dlsym gives a function this way.
  static const auto real = reinterpret_cast<Real>(dlsym(RTLD_NEXT, "flux_channel_attach_status"));
  const flux_status st = real(ch);
  if (st != FLUX_OK) {
    if (const auto f = std::exchange(in_take_refusal_window(), nullptr)) {
      f();
    }
  }
  return st;
}

namespace
{

auto text(const flux::Frame & v) -> std::string
{
  return std::string(static_cast<const char *>(v.data()), v.size());
}

auto unique_name(const char * test, std::uint64_t fingerprint = flux::kNoSchema) -> std::string
{
  return flux::detail::signpost_name("/cpp" + std::to_string(getpid()) + "_" + test, fingerprint);
}

auto status_of(void (*f)(const std::string &), const std::string & name) -> flux::Status
{
  try {
    f(name);
  } catch (const flux::Error & e) {
    return e.status();
  }
  return flux::Status::Ok;
}

TEST(Channel, TakesWhatWasPublished)
{
  flux::detail::Channel ch(16, 4);
  EXPECT_FALSE(ch.take());
  EXPECT_EQ(ch.publish("abc", 3), flux::Published::Ok);
  flux::Frame v = ch.take();
  ASSERT_TRUE(v);
  EXPECT_EQ(text(v), "abc");
  EXPECT_EQ(v.ticket(), 1u);
  EXPECT_GT(v.publish_ns(), 0u);
  EXPECT_EQ(ch.publish(std::string(17, 'x').data(), 17), flux::Published::TooLarge);
}

TEST(Channel, AMovedViewHoldsTheBorrow)
{
  flux::detail::Channel ch(8, 2);
  ch.qos(flux::QoS(2).max_borrow(2));
  ASSERT_EQ(ch.publish("a", 1), flux::Published::Ok);
  ASSERT_EQ(ch.publish("b", 1), flux::Published::Ok);
  flux::Frame a = ch.take();
  flux::Frame moved = std::move(a);
  EXPECT_FALSE(a);  // NOLINT(bugprone-use-after-move): a moved-from view is empty
  flux::Frame b = ch.take();
  EXPECT_EQ(text(moved), "a");
  EXPECT_EQ(ch.publish("c", 1), flux::Published::Backpressure);
  moved = flux::Frame();
  EXPECT_EQ(ch.publish("c", 1), flux::Published::Ok);
}

TEST(Channel, ALoanPublishesOnlyOnCommit)
{
  flux::detail::Channel ch(16, 2);
  {
    flux::Loan w = ch.loan();
    ASSERT_TRUE(w);
    EXPECT_EQ(w.capacity(), 16u);
    std::memcpy(w.data(), "dropped", 7);
  }
  EXPECT_FALSE(ch.take());
  flux::Loan w = ch.loan();
  std::memcpy(w.data(), "hello", 5);
  flux::Loan moved = std::move(w);
  EXPECT_EQ(w.commit(), flux::Published::InvalidArgument);  // NOLINT(bugprone-use-after-move)
  EXPECT_EQ(moved.commit(5), flux::Published::Ok);
  EXPECT_FALSE(moved);
  EXPECT_EQ(text(ch.take()), "hello");
}

// As Python's test_a_host_loan_and_frame_give_their_memory_in_one_call.
TEST(Channel, AHostLoanAndFrameGiveTheirMemoryInOneCall)
{
  flux::detail::Channel ch(4096, 4);
  flux::Loan w = ch.loan();
  ASSERT_TRUE(w);
  const flux::Memory m = w.memory();
  EXPECT_EQ(m.device_type, 1);
  EXPECT_EQ(m.device_id, 0);
  EXPECT_EQ(m.host_ptr, w.data());
  EXPECT_EQ(m.device_ptr, nullptr);
  EXPECT_EQ(m.size, w.capacity());
  std::memcpy(m.host_ptr, "abc", 3);
  ASSERT_EQ(w.commit(3), flux::Published::Ok);
  EXPECT_EQ(w.memory().device_type, 0);

  flux::Frame v = ch.take();
  ASSERT_TRUE(v);
  const flux::Memory f = v.memory();
  EXPECT_EQ(f.device_type, 1);
  EXPECT_EQ(f.host_ptr, v.data());
  EXPECT_EQ(f.device_ptr, nullptr);
  ASSERT_EQ(f.size, 3U);
  EXPECT_EQ(std::memcmp(f.host_ptr, "abc", 3), 0);
  v.release();
  EXPECT_EQ(v.memory().device_type, 0);
  EXPECT_EQ(v.memory().host_ptr, nullptr);
}

TEST(Channel, ATypedFrameCarriesItsShape)
{
  flux::detail::Channel ch(64, 2);
  ch.qos(flux::QoS().max_borrow(2));
  const std::array<float, 6> data{};
  ASSERT_EQ(ch.publish(data.data(), flux::DType::F32, {2, 3}), flux::Published::Ok);
  flux::Frame v = ch.take();
  ASSERT_TRUE(v);
  EXPECT_EQ(v.size(), sizeof(float) * data.size());
  EXPECT_EQ(v.meta().ndim, 2u);
  EXPECT_EQ(v.meta().dtype, FLUX_DTYPE_F32);
  EXPECT_EQ(v.meta().shape[1], 3u);

  flux::Loan w = ch.loan({4}, flux::DType::U16);
  ASSERT_TRUE(w);
  EXPECT_EQ(w.commit(), flux::Published::Ok);
  EXPECT_EQ(ch.take().meta().nbytes, 8u);
}

TEST(Channel, ASubscriberSeesThePublisherAcrossShm)
{
  const std::string name = unique_name("pubsub");
  auto pub = flux::detail::Channel::create(name, 64, 4);
  auto sub = flux::detail::Channel::open(name);
  EXPECT_TRUE(sub.payload_readonly());
  EXPECT_EQ(pub.publish("frame", 5), flux::Published::Ok);
  EXPECT_EQ(text(sub.take_blocking(1'000'000'000)), "frame");
  EXPECT_EQ(sub.publish("x", 1), flux::Published::NotPublisher);
  EXPECT_EQ(sub.slot_size(), 64u);
}

TEST(Channel, ALoansAuxBytesArriveWithItsFrame)
{
  const std::string name = unique_name("aux");
  auto pub = flux::detail::Channel::create(
    name, 64, 2, flux::kNoSchema, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS, {}, 32);
  auto sub = flux::detail::Channel::open(name);
  EXPECT_EQ(sub.aux_size(), 32u);
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  ASSERT_EQ(w.aux().size(), 32u);
  std::memcpy(w.aux().data(), "header", 6);
  w.set_aux_len(6);
  std::memcpy(w.data(), "px", 2);
  ASSERT_EQ(w.commit(2), flux::Published::Ok);
  flux::Frame v = sub.take_blocking(1'000'000'000);
  ASSERT_TRUE(v);
  EXPECT_EQ(text(v), "px");
  const auto aux = v.aux();
  EXPECT_EQ(std::string(aux.begin(), aux.end()), "header");
  v.release();
  EXPECT_TRUE(v.aux().empty());

  w = pub.loan();
  w.set_aux_len(33);
  EXPECT_EQ(w.commit(), flux::Published::TooLarge);
  EXPECT_TRUE(w.aux().empty());
  auto big = [](const std::string & n) {
    flux::detail::Channel::create(
      n, 64, 2, flux::kNoSchema, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS, {}, FLUX_MAX_AUX_SIZE + 1);
  };
  EXPECT_EQ(status_of(big, unique_name("auxbad")), flux::Status::InvalidArgument);
}

TEST(Channel, FailuresCarryTheirStatus)
{
  const std::string name = unique_name("status");
  auto open = [](const std::string & n) { flux::detail::Channel::open(n); };
  auto create = [](const std::string & n) { flux::detail::Channel::create(n, 64, 2); };
  EXPECT_EQ(status_of(open, name), flux::Status::NotReady);
  auto pub = flux::detail::Channel::create(name, 64, 2);
  EXPECT_EQ(status_of(create, name), flux::Status::PublisherExists);

  const std::string typed = unique_name("typed", 7);
  auto pub7 = flux::detail::Channel::create(typed, 64, 2, 7);
  EXPECT_EQ(status_of(open, typed), flux::Status::Mismatch);
}

// An executor attaches a subscription with no publisher on every pass: that is an empty result,
// not a thrown Error. Any other refusal still throws.
TEST(Channel, OpenIfReadyIsEmptyUntilAPublisherIsUp)
{
  using flux::detail::Channel;
  const std::string name = unique_name("ifready");
  const flux::detail::Watch watch(name);
  EXPECT_FALSE(Channel::open_if_ready(watch, flux::kNoSchema, flux::QoS{}));
  auto pub = Channel::create(name, 64, 2);
  std::optional<Channel> sub = Channel::open_if_ready(watch, flux::kNoSchema, flux::QoS{});
  ASSERT_TRUE(sub);
  EXPECT_EQ(pub.publish("abc", 3), flux::Published::Ok);
  EXPECT_EQ(text(sub->take()), "abc");

  const std::string typed = unique_name("ifready_typed", 7);
  const flux::detail::Watch typed_watch(typed);
  auto pub7 = Channel::create(typed, 64, 2, 7);
  try {
    (void)Channel::open_if_ready(typed_watch, flux::kNoSchema, flux::QoS{});
    FAIL() << "a fingerprint mismatch was not thrown";
  } catch (const flux::Error & e) {
    EXPECT_EQ(e.status(), flux::Status::Mismatch);
  }
}

TEST(Channel, ThePublisherSetsHowManyProcessesMaySubscribe)
{
  const std::string name = unique_name("maxsubs");
  auto pub = flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 64);
  EXPECT_EQ(flux::read_channel_stats(name).max_subscribers, 64u);
  auto create = [](const std::string & n) {
    flux::detail::Channel::create(n, 64, 2, flux::kNoSchema, {}, FLUX_MAX_SUBSCRIBERS + 1);
  };
  EXPECT_EQ(status_of(create, unique_name("maxbad")), flux::Status::InvalidArgument);
}

TEST(Channel, TheChannelChecksQoS)
{
  flux::detail::Channel ch(8, 4);
  ch.qos(flux::QoS(3).replay(2).max_borrow(1));
  EXPECT_EQ(ch.qos().depth(), 3u);
  EXPECT_EQ(ch.qos().replay(), 2u);
  EXPECT_EQ(ch.qos().max_borrow(), 1u);
  try {
    ch.qos(flux::QoS(2).transient_local(3));
    FAIL() << "replay deeper than depth was accepted";
  } catch (const flux::Error & e) {
    EXPECT_EQ(e.status(), flux::Status::InvalidArgument);
    EXPECT_NE(std::string(e.what()), "");
  }
  EXPECT_EQ(ch.qos().depth(), 3u);
  // rclcpp's name for the same setter.
  EXPECT_EQ(flux::QoS(3).transient_local(2).replay(), 2u);
}

TEST(Channel, AMovedFromChannelIsEmpty)
{
  flux::detail::Channel ch(16, 4);
  flux::detail::Channel moved = std::move(ch);
  // NOLINTBEGIN(bugprone-use-after-move): what a moved-from channel does is the test
  EXPECT_EQ(ch.publish("a", 1), flux::Published::InvalidArgument);
  EXPECT_EQ(ch.publish("a", flux::DType::U8, {1}), flux::Published::InvalidArgument);
  EXPECT_FALSE(ch.loan());
  EXPECT_FALSE(ch.take());
  EXPECT_FALSE(ch.take_blocking(-1));
  EXPECT_EQ(ch.slot_size(), 0u);
  EXPECT_EQ(ch.lost(), 0u);
  EXPECT_FALSE(ch.ready());
  EXPECT_EQ(ch.raw(), nullptr);
  EXPECT_THROW(ch.qos(flux::QoS(2)), flux::Error);
  // NOLINTEND(bugprone-use-after-move)
  EXPECT_EQ(moved.publish("a", 1), flux::Published::Ok);
}

// flux::gpu::fingerprint is computed again at compile time; a split from the C ABI would leave a
// GPU channel unread between C++ and Python or C.
TEST(Channel, TheGpuFingerprintIsTheCAbis)
{
  for (const std::uint64_t base :
       {std::uint64_t{0}, std::uint64_t{1}, std::uint64_t{0x1234},
        std::uint64_t{0x8000000000000000}, std::numeric_limits<std::uint64_t>::max()}) {
    EXPECT_EQ(flux::gpu::fingerprint(base), flux_gpu_fingerprint(base)) << base;
  }
}

// Built with -fsanitize=signed-integer-overflow, which aborts on an overflowing deadline.
// Under an executor, a refused attach leaves the subscription out, even once a place frees, until
// its publisher restarts: the executor's other sources must not stop for it.
TEST(Subscriber, ARefusedAttachLeavesItOutUntilThePublisherRestarts)
{
  const std::string name = unique_name("leftout");
  flux::detail::Subscriber sub(name, flux::kNoSchema, flux::QoS{}, {});
  // As a Subscription's does, it keeps the signpost and so its epoch count across the restart.
  const flux::detail::Announcement announced(name, "/leftout", "", false);
  std::optional<flux::detail::Channel> pub;
  pub.emplace(flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 1));
  std::array<int, 2> ready{};
  ASSERT_EQ(pipe(ready.data()), 0);
  const pid_t child = fork();
  if (child == 0) {
    const auto held = flux::detail::Channel::open(name);
    const char c = 1;
    if (write(ready[1], &c, 1) != 1) {
      _exit(1);
    }
    pause();
    _exit(0);
  }
  char c = 0;
  ASSERT_EQ(read(ready[0], &c, 1), 1);
  EXPECT_FALSE(sub.attach_for_executor());
  ASSERT_NE(sub.new_refusal(), nullptr);
  EXPECT_EQ(sub.new_refusal(), nullptr);
  kill(child, SIGKILL);
  waitpid(child, nullptr, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_FALSE(sub.attach_for_executor());
  EXPECT_FALSE(sub.take_for_executor());

  pub.reset();
  pub.emplace(flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 1));
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_TRUE(sub.attach_for_executor()) << sub.refusal();
  close(ready[0]);
  close(ready[1]);
}

// A publisher that restarts too fast for the orphan check and then has no place for this process:
// the take that finds the refusal leaves the subscription out like a refused attach.
TEST(Subscriber, ARefusedReAttachLeavesItOutUntilThePublisherRestarts)
{
  const std::string name = unique_name("leftout_fast");
  flux::detail::Subscriber sub(name, flux::kNoSchema, flux::QoS{}, {});
  std::optional<flux::detail::Channel> pub;
  pub.emplace(flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 1));
  ASSERT_TRUE(sub.attach_for_executor());
  pub.reset();
  pub.emplace(flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 1));
  std::array<int, 2> ready{};
  ASSERT_EQ(pipe(ready.data()), 0);
  const pid_t child = fork();
  if (child == 0) {
    const auto held = flux::detail::Channel::open(name);
    const char c = 1;
    if (write(ready[1], &c, 1) != 1) {
      _exit(1);
    }
    pause();
    _exit(0);
  }
  char c = 0;
  ASSERT_EQ(read(ready[0], &c, 1), 1);
  for (int i = 0; i < 3 && sub.refusal().empty(); ++i) {
    EXPECT_FALSE(sub.take_for_executor());
  }
  kill(child, SIGKILL);
  waitpid(child, nullptr, 0);
  ASSERT_NE(sub.new_refusal(), nullptr);
  EXPECT_NE(sub.refusal().find("no free subscriber number"), std::string::npos) << sub.refusal();
  EXPECT_FALSE(sub.attached());

  pub.reset();
  pub.emplace(flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 2));
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_TRUE(sub.attach_for_executor()) << sub.refusal();
  close(ready[0]);
  close(ready[1]);
}

// The refusal keeps the epoch the take's re-attach was refused at, so a publisher that restarts
// between that take and the refusal is tried, not left out until it restarts again.
TEST(Subscriber, APublisherRestartingAsATakeFindsItsReAttachRefusedIsTried)
{
  const std::string name = unique_name("leftout_window");
  flux::detail::Subscriber sub(name, flux::kNoSchema, flux::QoS{}, {});
  std::optional<flux::detail::Channel> pub;
  pub.emplace(flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 1));
  ASSERT_TRUE(sub.attach_for_executor());
  pub.reset();
  pub.emplace(flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 1));
  std::array<int, 2> ready{};
  ASSERT_EQ(pipe(ready.data()), 0);
  const pid_t child = fork();
  if (child == 0) {
    const auto held = flux::detail::Channel::open(name);
    const char c = 1;
    if (write(ready[1], &c, 1) != 1) {
      _exit(1);
    }
    pause();
    _exit(0);
  }
  char c = 0;
  ASSERT_EQ(read(ready[0], &c, 1), 1);
  // The take finds the refusal; before it is recorded the publisher restarts with room.
  in_take_refusal_window() = [&] {
    kill(child, SIGKILL);
    waitpid(child, nullptr, 0);
    pub.reset();
    pub.emplace(flux::detail::Channel::create(name, 64, 2, flux::kNoSchema, {}, 2));
  };
  for (int i = 0; i < 3 && sub.refusal().empty(); ++i) {
    EXPECT_FALSE(sub.take_for_executor());
  }
  EXPECT_FALSE(in_take_refusal_window()) << "no take reached the window";
  EXPECT_NE(sub.refusal().find("no free subscriber number"), std::string::npos) << sub.refusal();
  bool attached = false;
  for (int i = 0; i < 20 && !attached; ++i) {
    attached = sub.attach_for_executor();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(attached) << sub.refusal();
  close(ready[0]);
  close(ready[1]);
}

// Before its publisher, take_blocking sleeps on the signpost, which the publisher coming up wakes,
// rather than looking again every 100 ms.
TEST(Subscriber, TakeBlockingWakesWhenThePublisherComesUp)
{
  const std::string name = unique_name("tb_late");
  flux::detail::Subscriber sub(name, flux::kNoSchema, flux::QoS{}, {});
  std::atomic<bool> stop{false};
  std::chrono::steady_clock::time_point up{};
  std::thread late([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto pub = flux::detail::Channel::create(name, 64, 2);
    up = std::chrono::steady_clock::now();
    while (!stop) {
      (void)pub.publish("x", 1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
  const flux::Frame v = sub.take_blocking(2'000'000'000);
  const auto got = std::chrono::steady_clock::now();
  stop = true;
  late.join();
  ASSERT_TRUE(v);
  EXPECT_LT(got - up, std::chrono::milliseconds(40));
}

TEST(Subscriber, TheLongestTimeoutStillWaitsForAFrame)
{
  const std::string name = unique_name("tbmax");
  auto pub = flux::detail::Channel::create(name, 64, 2);
  flux::detail::Subscriber sub(name, flux::kNoSchema, flux::QoS{}, {});
  std::thread late([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    (void)pub.publish("x", 1);
  });
  const flux::Frame v = sub.take_blocking(std::numeric_limits<std::int64_t>::max());
  late.join();
  ASSERT_TRUE(v);
  EXPECT_EQ(text(v), "x");
}

TEST(Channel, OnlyAFullRingIsNotAFault)
{
  EXPECT_FALSE(flux::faulted(flux::Published::Ok));
  EXPECT_FALSE(flux::faulted(flux::Published::Backpressure));
  EXPECT_TRUE(flux::faulted(flux::Published::TooLarge));
  EXPECT_STREQ(flux::to_string(flux::Published::NotPublisher), "not a publisher");
}

}  // namespace
