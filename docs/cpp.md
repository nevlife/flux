# C++ 사용법

`flux_cpp`는 rclcpp 노드에서 사용하는 C++ API다. 네임스페이스는 `flux::`이고 C++17이다. 채널, 슬롯, 전달 규칙은 [concepts.md](concepts.md)에 있다.

## 패키지 설정

```xml
<depend>flux_cpp</depend>
<depend>flux_std_adapters</depend>  <!-- sensor_msgs/Image 같은 표준 메시지 어댑터를 사용하는 경우 -->
```

```cmake
find_package(rclcpp REQUIRED)
find_package(flux_cpp REQUIRED)
find_package(flux_std_adapters REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(camera_node src/camera_node.cpp)
target_link_libraries(camera_node flux_cpp::flux_cpp rclcpp::rclcpp ${sensor_msgs_TARGETS})
target_include_directories(camera_node PRIVATE ${flux_std_adapters_INCLUDE_DIRS})
```

| 헤더 | 내용 |
| --- | --- |
| `flux/publisher.hpp` | `flux::Publisher`, `Loan`, `Published`, `DType` |
| `flux/subscription.hpp` | `flux::Subscription`, `Frame`, `QoS` |
| `flux/executor.hpp` | `flux::Executor` |
| `flux/partitioned_executor.hpp` | `flux::PartitionedExecutor` |
| `flux/callback_scope.hpp` | `flux::CallbackScope`([콜백이 끝난 뒤 발행](#콜백이-끝난-뒤-발행)) |
| `flux/join.hpp` | `flux::Join`, `flux::JoinOptions`, `flux::JoinStats`, `flux::stamp_of`([Join](#join)) |
| `flux/component_manager.hpp` | `flux::ComponentManager`, `flux::run_component_container`(패키지 `flux_components`) |
| `flux/message_filters/subscriber.hpp` | `flux::message_filters::Subscriber` |
| `flux/topics.hpp` | `enumerate_topics`, `read_channel_stats` |
| `sensor_msgs/flux/image.hpp` | `flux_std_adapters`의 `sensor_msgs::flux_msg::Image` 어댑터 |

`create_publisher`와 `create_subscription`의 첫 인자는 노드다. `rclcpp::Node`, `rclcpp_lifecycle::LifecycleNode` 등 노드 interface 접근자를 가진 타입이 가능하다. 토픽 이름은 rclcpp처럼 namespace와 remap으로 해석한다.

## 발행

```cpp doc:cpp_publish
auto pub = flux::create_publisher(*node, "image");

constexpr std::size_t kHeight = 480;
constexpr std::size_t kWidth = 640;
std::vector<std::uint8_t> pixels(kHeight * kWidth * 3);
const flux::Published p = pub->publish(pixels.data(), flux::DType::U8, {kHeight, kWidth, 3});
if (flux::faulted(p)) {
  RCLCPP_ERROR(node->get_logger(), "publish: %s", flux::to_string(p));
}
```

```cpp
auto flux::create_publisher(node, topic, const PublisherOptions & options = {},
                            fingerprint = flux::kNoSchema) -> std::shared_ptr<Publisher>;
```

- rclcpp `create_publisher`처럼 `shared_ptr`를 반환한다. `flux::Publisher(node, topic, options, fingerprint)` 생성자도 같은 인자를 받는다. 생성자에서는 `options`를 생략할 수 없다.
- `PublisherOptions`의 필드는 `alloc`, `slot_size`, `slot_count`, `max_slot_size`, `max_slot_count`, `growth`(`flux::Growth`, 기본 `PowerOfTwo`), `device`, `stream`, `memory`, `max_subscribers`(기본 16), `aux_size`, `alloc_on_subscriber`, `image_slots`, `image_encoding`, `image_width`, `image_height`, `commit_after_callback`([콜백이 끝난 뒤 발행](#콜백이-끝난-뒤-발행)), `concurrent_publish`(기본 `true`, [동시 발행](concepts.md#스레드))이다. 선언한 `stream`이 `device`보다 우선한다.
- 기본값은 `flux.h`의 `FLUX_DEFAULT_SLOT_SIZE`, `FLUX_DEFAULT_SLOT_COUNT`, `FLUX_DEFAULT_MAX_SUBSCRIBERS`이고, Python과 같다. `slot_size`와 `slot_count` 0의 뜻은 [concepts.md](concepts.md#발행자와-슬롯)에 있다. 타입이 없는 발행자의 크기는 `FLUX_UNTYPED_SLOT_SIZE`(8 MiB, `Alloc::Slot` 발행자와 GPU 메모리 채널은 4 MiB), 문자열 자리는 `FLUX_SLOT_STRING_BYTES`(4096 B)다.
- `publish(data, dtype, shape)`는 배열을 슬롯에 한 번 복사한다. `publish(data, nbytes)`는 `u8[nbytes]`로 발행한다.
- 같은 채널에 살아 있는 발행자가 있으면 생성자가 `flux::Error`(`Status::PublisherExists`)를 던진다.
- `alloc`이 `Alloc::Slot`인 발행자와 GPU 메모리 채널 발행자의 소멸자는 flux가 그 채널의 슬롯을 추가하거나 슬롯 크기를 바꾸는 중이면 그 작업이 끝날 때까지 반환하지 않는다. 반환한 뒤에는 그 발행자의 loan, 붙잡아 둔 프레임, 끝나지 않은 GPU 작업이 없으면 같은 토픽의 발행자를 바로 생성 가능하다.
- `Publisher`는 복사도 이동도 불가능하다. trace와 mirror가 객체의 주소로 발행자를 가리키기 때문이다. 여러 개를 다루려면 `create_publisher`의 `shared_ptr`나 `std::optional::emplace`를 쓴다.

| 멤버 | 뜻 |
| --- | --- |
| `dropped()` | 링이 가득 차서 버린 프레임 수 |
| `slot_size()` | 슬롯 크기 |
| `topic_name()` | 해석된 토픽 이름 |
| `subscriber_count()` | 구독 중인 프로세스 수. 구독자가 없는 경우 프레임 생성을 건너뛰는 데 사용한다. 지금까지 사용된 구독자 번호마다 시스템 호출을 한 번 한다. 구독은 발행자에 연결된 뒤부터 센다. 발행자보다 먼저 만든 구독은 첫 대기나 take에서 연결된다([concepts.md](concepts.md#시작-순서와-재시작)) |

`publish()`와 `commit()`은 `flux::Published`를 반환한다. `flux::faulted(p)`는 `Ok`나 `Backpressure`가 아니면 참이다. `Backpressure`는 그 프레임 하나만 버렸다는 뜻이고, 나머지는 고칠 것이 있다는 뜻이다. 다만 `InUse`와, 완료 신호 상한이 설정된 채널의 `FenceFailed`는 다른 호출이나 GPU 작업이 끝나면 자동으로 해소된다.

| 값 | 뜻 |
| --- | --- |
| `Ok` | 발행했다 |
| `Backpressure` | 모든 슬롯이 점유되어 이 프레임을 버렸다 |
| `TooLarge` | 슬롯보다 크거나, 8차원을 넘거나, aux 길이가 `aux_size`보다 크다. 생성된 어댑터의 가변 필드는 arena가 비활성화되었거나 가득 찬 경우다. 1차원이 아닌 loan의 `commit(nbytes)`와 loan보다 큰 `nbytes`도 해당한다 |
| `NotPublisher` | 발행 불가능한 채널이다 |
| `InvalidArgument` | 정의되지 않은 dtype이거나, 슬롯이 없는 loan(이미 commit했거나 빈 loan)의 commit이다 |
| `InUse` | `concurrent_publish`를 비활성화한 발행자를 다른 스레드가 사용 중이다 |
| `FenceFailed` | CUDA 스트림을 기다리지 못했다. 완료 신호 상한이 없으면 그 슬롯은 다시 사용되지 않고, 있으면 작업이 끝난 뒤 반납된다 |
| `GpuWedged` | 프로세스의 GPU가 복구 불가능한 CUDA 오류로 멈췄다. 프로세스를 다시 시작한다 |

## loan으로 슬롯에 직접 쓰기

슬롯을 먼저 loan해 거기에 데이터를 바로 쓰면 복사가 없다([copy_model.md](copy_model.md)).

```cpp doc:cpp_loan
constexpr std::size_t kPoints = 1024;
flux::Loan slot = pub->loan({kPoints, 3}, flux::DType::F32);
if (slot) {
  auto * xyz = static_cast<float *>(slot.data());
  std::fill_n(xyz, kPoints * 3, 0.0F);
  if (flux::faulted(slot.commit())) {
    RCLCPP_ERROR(node->get_logger(), "commit failed");
  }
}
```

- 빈 슬롯이 없으면 `Loan`이 비어 있다(`false`).
- `loan()`은 shape 없이 슬롯 전체를 `u8`로 loan한다. `commit(nbytes)`는 1차원 loan을 `nbytes`로 줄여 발행한다.
- commit하지 않은 `Loan`이 소멸하거나 `abort()`를 호출하면 프레임은 발행되지 않는다. 그 슬롯의 이전 프레임은 이미 덮어쓰인 뒤다.
- loan 중인 슬롯은 링에서 제외된다. loan을 오래 유지하면 `Backpressure`가 늘어난다.
- `Loan`과 `Frame`은 이동만 가능하고 복사는 불가능하다. 두 타입은 `[[nodiscard]]`라, 받은 값을 버리면 컴파일러가 경고한다. `take()`가 돌려준 프레임을 버리면 그 프레임은 다시 받을 수 없다.
- 타입이 있는 loan은 `pub->loan({h, w, 3}, flux::DType::U8)`처럼 shape가 먼저다. Python과 numpy의 순서다.
- 발행자를 `aux_size`와 함께 생성하면 `slot.aux()`가 슬롯의 aux 영역(`aux_size` bytes)이고, `slot.set_aux_len(n)`으로 쓴 길이를 정한다. 구독자는 `Frame::aux()`로 그 길이만큼 읽는다. `aux_size`를 넘는 길이는 commit이 `TooLarge`로 거절한다.

## 구독과 executor

구독에 콜백을 주고 executor에 넣는다.

```cpp doc:cpp_subscribe
auto sub = flux::create_subscription(*node, "image", flux::QoS{}, [](const flux::Frame & frame) {
  std::cout << frame.size() << " bytes, " << unsigned{frame.meta().ndim} << " dimensions\n";
});

flux::Executor ex;
ex.add(*sub);
ex.add_node(node);
ex.spin();
```

```cpp
auto flux::create_subscription(node, topic, const QoS & qos, Callback callback,
                               const SubscriptionOptions & options = {},
                               fingerprint = flux::kNoSchema) -> std::shared_ptr<Subscription>;
```

- `flux::Subscription(node, topic, qos, callback, options, fingerprint)` 생성자도 같은 인자를 받는다. 생성자에서는 `options`를 생략할 수 없다. `SubscriptionOptions`의 필드는 `device`, `stream`, `memory`이고, 선언한 `stream`이 `device`보다 우선한다.
- 콜백(`Callback`)은 `std::function<void(Frame &&)>`다. `const flux::Frame &`로 받으면 슬롯은 콜백이 반환할 때 반납된다. 프레임을 move해서 보유하면 그 `Frame`을 해제할 때 반납되고, 해제는 어느 스레드에서든 가능하다.
- 한 구독이 동시에 보유 가능한 프레임은 QoS `max_borrow`개다. 그만큼 보유하는 동안 executor는 그 구독의 콜백을 호출하지 않고, 다음 프레임은 링에서 대기한다. depth보다 뒤처진 프레임은 `lost()`에 더해진다.
- QoS에 거절되는 값이 있으면 생성자가 예외를 던진다([qos.md](qos.md)). 발행자가 이미 있고 그 발행자가 구독을 거절해도(구독 프로세스 자리 부족 `Status::SubscribersFull` 등) 생성자가 `flux::Error`를 던진다.

`require_publisher_slots(n)`은 슬롯이 `n`개보다 적은 발행자를 거절한다. executor에 넣기 전에 호출한다.

| 경우 | 동작 |
| --- | --- |
| 호출 시점에 이미 연결되어 있다 | `flux::Error`(`Status::InvalidArgument`)를 던진다 |
| executor 아래에서 나중에 연결된다 | 로그를 한 번 남기고, 발행자가 재시작할 때까지 그 구독을 제외한다 |

- 발행자가 쓸 슬롯까지 남기려면 `n = max_borrow + 1`로 한다.
- 같은 토픽의 다른 구독이 점유한 슬롯은 이 검사에 포함되지 않는다.

`Frame`의 멤버는 다음과 같다.

| 멤버 | 뜻 |
| --- | --- |
| `data()`, `size()` | 슬롯 안 프레임의 주소와 크기(bytes). 읽기 전용이다 |
| `memory()` | 메모리 종류, CPU 주소, GPU 주소, 크기를 한 번에 담은 `flux::Memory`([gpu.md](gpu.md#메모리-정보)) |
| `meta()` | `ndim`, `dtype`(`FLUX_DTYPE_*`), `itemsize`, `nbytes`, `shape[]` |
| `ticket()` | 채널 안의 프레임 번호. 발행 순서대로 증가한다 |
| `publish_ns()` | commit 시각(`CLOCK_MONOTONIC`) |
| `stamp_ns()` | header의 stamp(ns), `std::optional<std::uint64_t>`. 최상위 `std_msgs/Header`가 없는 타입, stamp를 담기에 짧거나 GPU 메모리에 있는 프레임, 음수 stamp, 빈 `Frame`은 없음이다 |
| `release()` | 슬롯을 일찍 반납한다. 소멸자도 같은 일을 한다 |

### flux::Executor

`flux::Executor`는 `rclcpp::Executor`를 상속하고, flux 구독과 노드의 ROS 엔티티(구독, 타이머, 서비스, 클라이언트, waitable)를 한 번의 대기로 기다린다. 콜백은 모두 `spin()`을 호출한 스레드에서 실행된다.

| 멤버 | 뜻 |
| --- | --- |
| `add(sub, priority = 0)` | 콜백이 있는 구독을 넣는다. 콜백이 없으면 `flux::Error`(`Status::InvalidArgument`). 구독은 executor보다 오래 살아야 하고, 다른 executor에 넣지 않는다 |
| `add_node(node)` | rclcpp와 같다. spin 중에도 호출 가능하다. 노드에 나중에 생긴 엔티티와, 콜백 그룹에 넣은 flux 구독([컴포넌트 컨테이너](#컴포넌트-컨테이너))도 찾는다 |
| `spin()`, `spin_until_future_complete()` | `cancel()`, context 종료(Ctrl-C), 콜백 예외 중 하나가 일어날 때까지 실행한다. `spin_until_future_complete()`의 timeout은 준비된 일을 한 번 처리한 뒤에 보므로, rclcpp처럼 timeout 0도 준비된 콜백을 실행한다. 이미 완료된 future면 spin하지 않고 `SUCCESS`를 반환하고, 그 전에 호출한 `cancel()`은 다음 spin까지 남는다 |
| `cancel()` | 어느 스레드에서든 spin을 끝낸다. 실행 중인 콜백이 반환하면 spin이 끝나고, 그 뒤에 밀려 있던 프레임과 ROS 콜백은 다음 spin이 처리한다. spin 전에 호출하면 다음 spin이 바로 끝난다 |
| `spin_once()`, `spin_some()`, `spin_all()` | `flux::Error`(`Status::Unsupported`)를 던진다. rclcpp wait set 기준으로 처리량을 정해 flux 구독을 건너뛰기 때문이다. `rclcpp::Executor &`로 받는 코드에 넘길 때도 같으므로, 그 코드가 이 셋을 부르지 않는지 확인한다 |

- 우선순위가 큰 구독이 먼저 실행되고, 같은 우선순위는 한 프레임씩 번갈아 실행된다. pass마다 flux 콜백을 64개까지 실행한다.
- ROS 작업이 준비되면 executor는 flux 콜백 사이에서 ROS 작업을 실행하고, ROS 작업을 1 ms 실행한 뒤에는 대기 중인 flux 작업에 차례를 넘긴다. 그래서 한쪽이 계속 바빠도 다른 쪽이 밀리지 않는다.
- 한 executor의 flux 구독은 127개까지다. 그보다 많으면 `PartitionedExecutor`로 나눈다.
- 구독이 연결할 때 거절되면(구독 프로세스 자리 부족, 메모리 부족 등) executor는 이유를 로그로 한 번 남기고 그 구독만 제외한다. 제외된 구독은 발행자가 재시작하면 재연결을 시도한다.
- 콜백의 예외는 `spin()` 밖으로 전달된다.
- 커널이 Linux 5.16 미만이거나 seccomp가 `futex_waitv`를 막으면 `flux::Executor`와 `PartitionedExecutor`의 생성자가 `flux::Error`(`Status::Unsupported`)를 던진다([concepts.md](concepts.md#메모리와-컨테이너)).

### 콜백이 끝난 뒤 발행

`PublisherOptions::commit_after_callback`을 켜면, flux executor가 실행하는 콜백 안에서 한 `publish()`와 `commit()`은 그 콜백이 반환할 때 발행된다. 그 전에는 구독자가 프레임을 보지 못하고 깨어나지도 않는다. 한 단계(콜백)의 출력이 그 단계가 끝난 뒤에만 다음 단계에 닿게 하는 설정이다.

- 콜백이 반환하면 붙잡아 둔 프레임을 만든 순서대로 발행한다. 발행자가 여럿이어도 만든 순서를 따른다.
- 콜백이 예외를 던지면 붙잡아 둔 프레임은 발행하지 않고 슬롯을 돌려준다. 그 프레임의 `publish()`가 `Published::Ok`를 반환했더라도 발행되지 않는다.
- 붙잡아 둔 프레임은 loan처럼 슬롯을 하나씩 점유한다. 쓸 슬롯이 없으면 이 발행자가 그 콜백에서 붙잡아 둔 가장 오래된 프레임을 버리고(`dropped()`에 센다) 새 프레임을 받는다. 나머지의 순서는 그대로다. 버릴 것이 없거나 버려도 슬롯이 돌아오지 않으면(구독자가 쥔 슬롯, GPU 작업이 남은 슬롯) `Backpressure`다.
- 해당하는 콜백은 flux 구독의 콜백, `Join`의 콜백, `flux::Executor`와 `PartitionedExecutor`가 실행하는 ROS 콜백(타이머, 구독, 서비스 등), 그리고 `flux::CallbackScope`로 연 범위다. 그 밖에서 하거나 다른 스레드에서 한 발행은 바로 발행된다.
- 콜백 안에서 다른 executor를 spin하거나 `CallbackScope`를 열면, 그 안에서 만든 프레임은 바깥 콜백이 반환할 때 발행된다.
- 발행되는 시점은 콜백이 끝난 순간이고 정해진 시각이 아니다. 지연은 짧지만, 발행 시각이 콜백의 실행 시간만큼 흔들린다.
- 여러 토픽의 출력은 발행한 순서대로 하나씩 나가고, 한꺼번에 나가지 않는다. 두 토픽을 함께 읽는 쪽은 그 사이에 한쪽만 새것인 순간을 볼 수 있다.
- 콜백 안에서 발행자를 없애도 붙잡아 둔 프레임은 콜백이 끝날 때 발행된다. 그때까지 같은 토픽의 발행자를 새로 만들면 `PublisherExists`다.
- 같은 콜백 안에서 응답을 기다리는 요청을 보내는 발행자에는 켜지 않는다. 요청이 콜백이 끝나야 나가므로 응답이 오지 않는다.
- 슬롯 크기를 flux에 맡긴 발행자는 붙잡아 둔 프레임이 있는 동안 더 큰 슬롯으로 옮기지 않는다. 옮기는 것은 콜백이 반환한 뒤의 발행부터다.
- ROS 2 mirror(`mirror_to_ros()`)는 발행된 프레임을 읽으므로, ROS 토픽에도 콜백이 반환한 뒤에 나간다.
- 끈 상태(기본)에서는 발행 경로에 비용이 없다. 콜백마다 범위를 열고 닫는 일은 켠 발행자가 없어도 실행된다. 그래서 콜백 안에서 생성한 발행자의 발행도 그 콜백이 끝날 때 나간다.

flux가 실행하지 않는 콜백(다른 rclcpp executor의 콜백, 사용자 스레드의 반복)은 `flux::CallbackScope`로 범위를 연다. 범위가 끝날 때 붙잡아 둔 프레임을 발행하고, 예외로 끝나면 버린다.

```cpp
void tick()
{
  const flux::CallbackScope scope;
  (void)pub->publish(data.data(), data.size());
}
```

### 콜백 감싸기

`on_callback(hook)`을 주면 executor는 flux 구독, `Join`, flux message_filters 입력의 콜백을 직접 부르지 않고 `hook(frames, count, latest, run)`을 부른다. 훅이 `run()`을 부르면 콜백이 실행된다. 콜백마다 스레드 우선순위를 정하는 것처럼, 콜백 앞뒤에 할 일을 노드 코드 밖에서 정하는 위치다.

```cpp doc:cpp_on_callback
flux::Executor ex;
ex.add(*sub);
ex.on_callback([](
                 const flux::Frame * frames, std::size_t count, std::size_t latest,
                 const std::function<void()> & run) {
  std::optional<std::uint64_t> oldest;
  for (std::size_t i = 0; i < count - latest; ++i) {  // a Join's latest inputs left out
    if (const auto stamp = frames[i].stamp_ns(); stamp && (!oldest || *stamp < *oldest)) {
      oldest = stamp;
    }
  }
  std::cout << "oldest stamp " << oldest.value_or(0) << " ns\n";
  run();  // the callback, once
});
ex.spin();
```

```cpp
using flux::CallbackHook = std::function<void(
  const Frame * frames, std::size_t count, std::size_t latest, const std::function<void()> & run)>;
void flux::Executor::on_callback(CallbackHook hook);
```

- `frames`는 콜백이 받는 프레임이다. 구독과 message_filters 입력은 1개, `Join`은 콜백과 같은 순서의 입력 전부다. 빠진 입력은 빈 `Frame`이다. 콜백이 프레임을 move할 수 있으므로 `run()` 전에 읽는다.
- `latest`는 `frames` 끝의 몇 개가 `Join`의 `latest` 입력인지다. `latest` 입력의 프레임은 새 프레임이 올 때까지 매 실행에 다시 전달되므로, 그 stamp는 이번 실행이 소비한 프레임의 나이가 아니다. 구독, message_filters 입력, key로 묶는 `Join`은 0이다.
- 훅은 `run()`을 한 번, 훅을 부른 스레드에서, 훅이 실행되는 동안 부른다. 두 번째 호출, 다른 스레드의 호출, 훅이 반환한 뒤의 호출은 `std::logic_error`다. 훅이 `run`을 복사해 두었다가 반환한 뒤 불러도 해제된 스택을 읽지 않는다. 부르지 않으면 콜백은 실행되지 않고, 프레임은 콜백이 실행된 것처럼 반납된다.
- 훅과 콜백은 같은 스레드에서, 콜백이 끝난 뒤 발행([위](#콜백이-끝난-뒤-발행))의 범위 안에서 실행된다. 훅이나 `run()`의 예외는 콜백의 예외와 같다. 프레임은 반납되고 붙잡아 둔 프레임은 발행되지 않으며 `spin()`이 그 예외를 던진다.
- ROS 콜백(타이머, 구독, 서비스 등)에는 프레임이 없으므로 훅을 거치지 않는다.
- 훅이 없으면 콜백마다 분기 하나만 더 실행한다. 할당은 없다.
- spin 중에는 `std::logic_error`, 빈 훅과 두 번째 훅은 `flux::Error`(`Status::InvalidArgument`)다.

## executor 없이 읽기

콜백에 `{}`를 주어 콜백 없이 만든 구독은 직접 읽는다.

```cpp doc:cpp_take
auto sub = flux::create_subscription(*node, "image", flux::QoS{}, {});
```

```cpp doc:cpp_take_frames
while (flux::Frame frame = sub->take()) {
  std::cout << "frame " << frame.ticket() << ", " << frame.size() << " bytes\n";
}
if (flux::Frame frame = sub->take_blocking(std::chrono::milliseconds(100))) {
  std::cout << "one more, " << frame.size() << " bytes\n";
}
```

- `take()`는 아직 받지 않은 가장 오래된 프레임을 반환한다. 없으면 빈 `Frame`이다.
- `take_blocking(timeout)`(`std::chrono::nanoseconds`, 기본은 무한)은 프레임이 도착할 때까지 기다리고, 음수면 무한히 기다린다. 발행자가 없으면 발행자도 기다린다. 노드의 context가 종료되면 100 ms 안에, view를 `max_borrow`개 보유 중이면 즉시 빈 결과를 반환한다.
- executor가 한 번이라도 처리한 구독에서 `take()`와 `take_blocking()`을 호출하면 `std::logic_error`를 던진다. executor와 사용자가 프레임을 나눠 받게 되기 때문이다. 두 스레드가 한 구독을 동시에 써도, fork한 자식이 부모에게서 받은 구독에서 take해도 같다([concepts.md](concepts.md#fork)). take가 던지는 예외는 이 셋뿐이다.
- 생성한 뒤에 연결되는 발행자가 구독을 거절하면(구독자 자리 부족, 슬롯 수 부족, 다른 layout 등) take는 빈 결과를 돌려주고 `refusal()`이 이유를 담는다. 발행자가 재시작할 때까지 다시 붙지 않는다. executor 아래에서와 같다.
- `slot_size()`, `slot_count()`, `aux_size()`는 연결된 발행자의 슬롯 크기, 개수, aux 크기다. 연결 전에는 0이다.

구독의 상태 값은 어느 스레드에서든 읽기 가능하다.

| 멤버 | 뜻 |
| --- | --- |
| `attached()` | 발행자의 세그먼트에 연결되어 있다 |
| `lost()` | 받지 못한 프레임 수. 재시작과 관계없이 누적한다 |
| `refused()` | 빈 결과의 이유별 수([qos.md](qos.md)) |
| `attach_generation()` | 재연결마다 바뀐다 |
| `resizes()` | 발행자가 슬롯을 키워 새 공유 메모리로 옮겨 간 횟수([concepts.md](concepts.md#발행자와-슬롯)) |
| `qos()`, `topic_name()`, `has_callback()` | 생성 시 정한 값 |

## QoS

```cpp doc:cpp_qos
const flux::QoS qos = flux::QoS(4).transient_local(2).max_borrow(2);
auto sub = flux::create_subscription(*node, "cmd", qos, {});
```

`replay(n)`과 `transient_local(n)`은 같은 값을 정한다. 앞의 것은 Python `QoS(replay=n)`과 같은 이름이고, 뒤의 것은 rclcpp의 이름이다. 값의 뜻은 [qos.md](qos.md)에 있다.

## 생성 메시지 사용

`.msg`에서 생성한 어댑터는 fingerprint와 `View`, `Builder`를 제공한다. 생성 방법과 접근자 규칙은 [messages.md](messages.md)에 있다.

```cpp doc:cpp_adapter_publish
auto pub = flux::create_publisher(*node, "image", flux::PublisherOptions(), Image::kFingerprint);

constexpr std::uint32_t kHeight = 480;
constexpr std::uint32_t kWidth = 640;

Image::Builder b = Image::build__(*pub);
if (b) {
  const builtin_interfaces::msg::Time stamp = node->now();
  b.set__header__stamp(stamp.sec, stamp.nanosec);
  b.set__header__frame_id("camera");
  b.set__height(kHeight);
  b.set__width(kWidth);
  b.set__encoding("rgb8");
  b.set__step(kWidth * 3);
  flux::wire::Span<std::uint8_t> data = b.alloc__data(std::size_t{kHeight} * kWidth * 3);
  std::fill(data.begin(), data.end(), 0);
  if (flux::faulted(b.commit__())) {
    RCLCPP_ERROR(node->get_logger(), "image not published");
  }
}
```

여기서 `Image`는 `sensor_msgs::flux_msg::Image`다.

- `build__(pub)`가 슬롯을 loan하고, `Builder`가 필드를 슬롯에 바로 쓴다.
- 빈 슬롯이 없으면 `Builder`가 `false`이고, `commit__()`은 `Backpressure`를 반환한다.
- `alloc__data(n)`이 반환하는 span은 슬롯 안을 가리키고, 자리가 없으면 비어 있다. 그러므로 `n`이 아니라 span의 `size()`만큼 채운다.

받은 프레임은 `View`로 읽는다.

```cpp doc:cpp_adapter_read
const Image::View img(frame);
const std::string_view encoding = img.encoding();
const flux::wire::Span<const std::uint8_t> data = img.data();
if (img.ok__()) {
  std::cout << img.width() << 'x' << img.height() << ' ' << encoding << ", " << data.size()
            << " bytes\n";
}
```

- `View` 접근자의 반환값은 슬롯을 가리키므로 `Frame`이 살아 있는 동안만 유효하다.
- 프레임이 스키마와 맞지 않으면 `ok__()`가 `false`가 되고 이후 접근자는 빈 값을 반환한다. 읽은 뒤에 `ok__()`를 확인한다.

ROS 메시지 객체는 `<pkg>/flux/<name>_ros.hpp`의 함수로 변환한다. 필드 전체를 복사한다.

```cpp doc:cpp_ros_bridge_publish
Image::Builder b = Image::build__(*pub);
sensor_msgs::flux_msg::msg_to_frame(msg, b);
if (flux::faulted(b.commit__())) {
  RCLCPP_ERROR(node->get_logger(), "image not published");
}
```

```cpp doc:cpp_ros_bridge_read
const sensor_msgs::msg::Image copy = sensor_msgs::flux_msg::frame_to_msg(Image::View(frame));
```

ROS 2 노드도 같은 토픽을 구독해야 하면 발행자에서 `mirror_to_ros()`를 호출해 같은 이름의 ROS 2 토픽에도 발행한다. 인자가 없으면 `flux_bridge`와 같은 규칙으로 그 토픽의 ROS 2 구독자가 요청한 reliability와 durability를 따르고, `mirror_to_ros(qos)`는 준 QoS 그대로 발행한다([ros2_tools.md](ros2_tools.md#발행자의-ros-2-mirror)).

## PartitionedExecutor

`PartitionedExecutor`는 콜백 그룹마다 스레드 하나와 `flux::Executor` 하나를 생성한다. 콜백이 느려도 그 그룹만 늦어진다.

```cpp doc:cpp_partitioned
auto camera = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
auto sub = flux::create_subscription(*node, "image", flux::QoS{}, [](const flux::Frame & frame) {
  std::array<char, 16> name{};
  pthread_getname_np(pthread_self(), name.data(), name.size());
  std::cout << name.data() << ": " << frame.size() << " bytes\n";
});

flux::PartitionedExecutor ex;
ex.add(*sub, camera);
ex.add_node(node);
ex.on_thread_start(camera, [] { pthread_setname_np(pthread_self(), "camera"); });
ex.spin();
```

| 멤버 | 뜻 |
| --- | --- |
| `add(sub, group, priority = 0)` | 구독을 그룹에 넣는다. 그룹은 `add_node()`로 넣은 노드의 것이어야 한다 |
| `add_node(node)` | 노드의 그룹마다 스레드를 생성한다. spin 중에 생긴 그룹도 포함한다. spin 중에 호출하면 그 노드의 스레드가 모두 시작된 뒤 반환한다. 거절할 그룹이 있으면 스레드를 시작하지 않고 예외를 던진다 |
| `remove_node(node)` | 노드의 그룹 스레드를 멈추고 join한 뒤 반환한다. 이후 노드를 소멸시켜도 된다. 그 그룹 스레드 안에서는 호출하지 않는다 |
| `on_thread_start(group, fn)` | 그룹 스레드가 실행되기 전에 그 스레드에서 `fn`을 호출한다. 스레드 우선순위와 CPU를 정하는 위치다 |
| `on_thread_start(fn)` | 모든 그룹의 스레드가 실행되기 전에 `fn(node, group)`을 호출한다. 그룹별 훅보다 먼저 실행된다. 하나만 설정 가능하다 |
| `on_callback(group, hook)` | 그룹 스레드의 [`on_callback`](#콜백-감싸기)이다. 다른 그룹의 콜백에는 적용되지 않는다. `on_thread_start(group, fn)`과 같이 spin 중에는 `std::logic_error`, 그룹마다 하나이고, 스레드가 맡지 않는 그룹이면 `spin()`이 거절한다 |
| `on_callback(make)` | 자기 훅이 없는 그룹마다, 그 그룹의 스레드에서 thread-start 훅보다 먼저 `make(node, group)`을 호출한다. 반환한 훅이 그 그룹의 훅이고, 빈 훅이면 훅이 없다. 하나만 설정 가능하다 |
| `add(join, group, priority = 0)` | [`Join`](#join)의 입력을 모두 그룹에 넣는다 |
| `add_sync_group(inputs...)` | 한 message_filters synchronizer의 입력들을 알린다. 입력들이 여러 그룹에 흩어져 있으면 `spin()`이 거절한다 |
| `spin()` | 어느 스레드에서든 첫 오류가 발생하면 모든 스레드를 멈추고 그 오류를 다시 던진다 |
| `cancel()` | 어느 스레드에서든, signal handler에서도 호출 가능하다 |

- Reentrant 그룹은 거절한다(`flux::Error`, `Status::InvalidArgument`). `spin()`이 시작할 때, spin 중의 `add_node()`, spin 중에 그런 그룹이 생긴 때다. 마지막 경우는 `spin()`이 그 오류로 끝난다. 한 스레드로는 콜백을 동시에 실행 불가능하기 때문이다.
- executor에 자동으로 추가되지 않는 그룹(`automatically_add_to_executor_with_node = false`)은 구독을 배정받은 경우에만 스레드를 받는다.
- 다른 executor가 실행 중인 그룹은 rclcpp의 `add_node`처럼 건드리지 않는다. 다만 그 그룹에 `add()`로 구독을 배정했으면 `spin()`이 거절한다.
- 훅의 예외는 콜백의 예외와 같이 모든 스레드를 멈추고 `spin()`에서 다시 던진다.
- 그룹이 다르면 콜백이 동시에 실행된다. 그룹 사이에서 공유하는 상태는 사용자가 보호한다.

## 컴포넌트 컨테이너

컴포넌트 노드는 자기를 실행할 executor를 정하지 않으므로, flux 구독을 executor에 `add()`하지 않고 콜백 그룹에 넣는다. 그 그룹을 실행하는 flux executor(`flux::Executor`, `PartitionedExecutor`, 아래 컨테이너)가 구독을 찾아 그 그룹의 스레드에서 실행한다.

```cpp doc:cpp_component
class Camera : public rclcpp::Node
{
public:
  explicit Camera(const rclcpp::NodeOptions & options)
  : Node("camera", options),
    group_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
  {
    sub_ = flux::create_subscription(*this, "image", flux::QoS{}, [](const flux::Frame & frame) {
      std::cout << "camera: " << frame.size() << " bytes\n";
    });
    sub_->add_to_callback_group(*this, group_);
  }

private:
  rclcpp::CallbackGroup::SharedPtr group_;
  std::shared_ptr<flux::Subscription> sub_;
};
```

```cpp
RCLCPP_COMPONENTS_REGISTER_NODE(Camera)
```

```cpp
void Subscription::add_to_callback_group(node, group = nullptr, priority = 0);
void message_filters::Subscriber<Adapter>::add_to_callback_group(node, group = nullptr, priority = 0);
```

- `group`을 비우면 노드의 기본 그룹에 넣는다. 한 번만 호출하고, 같은 구독을 executor의 `add()`에 다시 넣지 않는다. 두 번째 호출은 `std::logic_error`이고, 콜백이 없는 구독은 `flux::Error`(`Status::InvalidArgument`)다.
- 구독은 그 그룹을 실행하는 executor보다 오래 살아야 한다. 노드의 멤버로 선언하면 충족된다. 컨테이너가 노드를 소멸시키기 전에 그 노드의 스레드를 멈추기 때문이다.

> **주의:** spin 중에 구독만 소멸시키면(rclcpp 구독을 `reset()`하는 것처럼) executor가 해제된 메모리를 읽는다.

- `flux::Executor`에서는 `remove_node()` 뒤에도 그 노드에서 찾은 flux 구독이 executor가 소멸할 때까지 실행된다.
- rclcpp executor(rclcpp_components의 `component_container` 등)가 그 그룹을 실행하면 구독에 프레임이 전달되지 않고, flux가 error 로그를 한 번 남긴다.
- 한 message_filters synchronizer의 입력은 같은 그룹에 넣는다.

### 컨테이너 실행

`flux_components` 패키지의 `component_container`는 rclcpp_components의 컨테이너와 같은 서비스(`~/_container/load_node`, `unload_node`, `list_nodes`)를 제공하므로 `ros2 component load`와 launch의 `ComposableNodeContainer`를 그대로 사용 가능하다.

```bash
ros2 run flux_components component_container --ros-args -r __node:=perception_container
ros2 component load /perception_container my_pkg my_pkg::Camera
```

```python
ComposableNodeContainer(
    name="perception_container",
    namespace="",
    package="flux_components",
    executable="component_container",
    composable_node_descriptions=[ComposableNode(package="my_pkg", plugin="my_pkg::Camera")],
)
```

- 로드한 노드의 콜백 그룹마다 스레드 하나(`flux-g<N>`)가 실행된다. 컨테이너 자신의 서비스도 자기 그룹의 스레드에서 실행된다.
- Reentrant 그룹이 있는 노드의 로드는 거절하고, 응답의 `error_message`에 노드와 이유를 적는다. 로드 후에 Reentrant 그룹이 생기면 컨테이너가 멈춘다.
- 자동으로 추가되지 않는 그룹(`automatically_add_to_executor_with_node = false`)과 다른 executor가 실행 중인 그룹은 건드리지 않는다. 예를 들어 `use_sim_time`의 `/clock` 그룹은 rclcpp의 TimeSource가 자기 스레드에서 실행한다.
- 로드 후에 생긴 그룹은 100 ms 안에 스레드를 받는다.
- unload는 그 노드의 스레드를 모두 멈춘 뒤 노드를 소멸시킨다.
- 프로세스 이름(`/proc/<pid>/comm`)은 컨테이너 노드 이름의 앞 15 B이므로, 컨테이너가 여럿이어도 `ps`나 스케줄러에서 구별된다.
- 콜백의 예외는 컨테이너를 종료한다.

### 컨테이너 확장

`flux::ComponentManager`를 상속해 훅을 override하고, 훅에서 그룹마다 스레드 우선순위와 CPU를 정한다.

```cpp
class MyManager : public flux::ComponentManager
{
protected:
  void on_node_added(const NodeBase::SharedPtr & node) override;
  void on_thread_start(
    const NodeBase::SharedPtr & node, const rclcpp::CallbackGroup::SharedPtr & group) override;
};

int main(int argc, char ** argv)
{
  return flux::run_component_container<MyManager>(argc, argv);
}
```

| 멤버 | 뜻 |
| --- | --- |
| `ComponentManager(node_name = "ComponentManager", options = ...)` | 기본 `options`는 rclcpp_components의 매니저와 같다 |
| `on_node_added(node)` | 노드를 로드하는 스레드에서, 노드의 스레드가 시작되기 전에 호출한다. 예외를 던지면 로드를 거절한다 |
| `on_thread_start(node, group)` | 각 그룹의 스레드에서 첫 콜백 전에 호출한다. 컨테이너 자신의 그룹과 나중에 생긴 그룹도 포함한다. 예외를 던지면 컨테이너가 멈춘다 |
| `callback_hook(node, group)` | 각 그룹의 스레드에서 `on_thread_start` 전에 호출한다. 반환한 훅이 그 그룹의 [`on_callback`](#콜백-감싸기)이다. 기본 구현은 빈 훅을 반환하고, 그러면 콜백 경로에 비용이 없다 |
| `spin()`, `cancel()` | 컨테이너를 실행하고 멈춘다. `cancel()`은 signal handler에서도 호출 가능하다. `spin()`은 매니저 소멸 전에 반환해야 한다 |
| `run_component_container<Manager>(argc, argv)` | `rclcpp::init`, `Manager` 생성, 프로세스 이름 설정, `spin()`, `rclcpp::shutdown`을 하는 `main`이다. 종료 코드를 반환한다. `Manager`는 인자 없이 생성 가능해야 한다 |

```cmake
find_package(flux_components REQUIRED)
add_executable(my_container src/my_container.cpp)
target_link_libraries(my_container flux_components::flux_components)
```

## 여러 토픽 묶기

여러 토픽의 프레임을 콜백 하나로 받는 방법은 두 가지다.

| 필요한 동작 | 사용할 것 |
| --- | --- |
| stamp로 묶고, 한쪽이 오지 않으면 온 것만으로 실행한다 | [`Join`과 `key`](#번호로-짝짓기) |
| stamp가 아닌 순번으로 묶는다 | [`Join`과 `key`](#번호로-짝짓기) |
| 한 토픽의 프레임마다 다른 토픽의 최신 값을 함께 받는다 | [`Join`의 `latest`](#join) |
| 모든 토픽의 프레임이 모인 세트만 받는다 | [message_filters](#message_filters) |
| flux 토픽과 ROS 토픽을 함께 묶는다 | [message_filters](#message_filters) |

## message_filters

flux 토픽을 message_filters의 입력으로 사용한다. flux 토픽끼리 묶는 것도, flux 토픽과 ROS 토픽을 섞는 것도 가능하다.

```cpp doc:cpp_message_filters
using Input = flux::message_filters::Subscriber<Image>;
using Frame = std::shared_ptr<const Input::Message>;
using Policy = message_filters::sync_policies::ApproximateTime<Input::Message, Input::Message>;

Input left(*node, "left/image", 10);
Input right(*node, "right/image", 10);
message_filters::Synchronizer<Policy> sync(Policy(10), left, right);
const auto on_pair = [](const Frame & l, const Frame & r) {
  std::cout << "pair at " << l->header.stamp.sec << " s: " << l->view().width() << ", "
            << r->view().width() << '\n';
};
sync.registerCallback(std::bind(on_pair, std::placeholders::_1, std::placeholders::_2));

flux::Executor ex;
ex.add(left);
ex.add(right);
ex.spin();
```

- `Subscriber<Adapter>(node, topic, queue_size, qos = {})`의 `queue_size`는 synchronizer나 Cache의 큐 크기다.
- 큐에 들어가는 `StampedFrame`은 슬롯을 점유한 프레임과 header(stamp, `frame_id`)를 담고, `view()`로 어댑터의 `View`를 반환한다. 프레임 데이터는 복사하지 않고 header만 복사한다.
- 큐에 든 프레임은 슬롯을 점유하므로 `Subscriber`는 `max_borrow`를 `queue_size + 1` 이상으로 올리고, 슬롯이 `queue_size`개 이하인 발행자를 거절한다. 생성자에서 연결되는 경우 `flux::Error`를 던지고, executor 아래에서는 로그를 한 번 남긴 뒤 발행자가 재시작할 때까지 그 입력을 제외한다.
- 어댑터에 `std_msgs/Header header`가 있어야 한다. header를 읽지 못하거나 stamp가 음수인 프레임은 넘기지 않고 `unreadable()`로 센다. `forwarded()`는 넘긴 수다.
- 한 synchronizer의 입력은 한 스레드에서 실행되어야 하고, `flux::Executor`에서는 늘 충족된다. `PartitionedExecutor`에서는 입력을 같은 그룹에 넣고 `add_sync_group()`으로 알린다.

## Join

`flux::Join`은 콜백 없이 만든 구독 여러 개에 콜백 하나를 붙이고, 입력마다 프레임 하나를 넘긴다. `each`의 프레임이 언제 실행할지를 정하고, `flux::JoinOptions`의 `latest`는 그때의 최신 값을 더한다.

| 입력 | 넘기는 프레임 | 실행 조건 |
| --- | --- | --- |
| `each` | 아직 콜백에 넘기지 않은 가장 오래된 프레임. 한 번만 넘긴다 | 그런 프레임이 있다 |
| `latest` | 지금까지 받은 가장 새 프레임. 새것이 올 때까지 실행마다 같은 것을 넘긴다 | 첫 프레임을 받았다 |

```cpp
using Callback = std::function<void(std::vector<flux::Frame> &)>;
flux::Join(const std::vector<std::reference_wrapper<flux::Subscription>> & each,
           Callback callback, const flux::JoinOptions & options = {});

// 영상마다 한 번, 그때의 가장 새 자세와 함께
flux::JoinOptions options;
options.latest = {pose};
flux::Join join({image}, on_image_and_pose, options);
```

- `each`와 `latest`는 구독의 레퍼런스 목록이다. `{left, right}`처럼 중괄호로 적거나, 실행 중에 만든 `std::vector<std::reference_wrapper<flux::Subscription>>`을 넘긴다.
- `JoinOptions`의 필드는 `latest`, `key`, `tolerance`, `timeout`이다. `key`, `tolerance`, `timeout`은 [번호로 짝짓기](#번호로-짝짓기)에 있다. C++20에서는 `{.latest = {pose}, .timeout = 50ms}`처럼 지정 초기화로 적는다. 빠진 필드는 기본값이다.
- Python의 `flux.Join`은 같은 필드를 같은 순서의 이름 인자로 받는다. 시간은 초 단위이고 이름이 `tolerance_sec`, `timeout_sec`이다.
- 콜백은 프레임을 `each`의 순서로, 이어서 `latest`의 순서로 받는다.
- 모든 입력이 실행 조건을 만족하면 콜백을 실행한다. `latest` 입력의 새 프레임만으로는 실행하지 않는다. `latest` 입력도 첫 프레임을 받기 전에는 실행하지 않고, 기다림에 시간 제한은 없다.
- `JoinOptions`의 `key`가 없으면 stamp를 비교하지 않고, `each` 입력끼리 도착한 순서로 하나씩 짝을 짓는다. stamp나 순번으로 짝을 지으려면 [`key`](#번호로-짝짓기)를 지정한다.
- `each` 입력은 다른 입력을 기다리는 동안 프레임 하나를 받아 두고(슬롯 하나 점유), 그 뒤의 프레임은 링에서 기다린다. take는 그 구독의 QoS depth만큼 가장 새 프레임만 남기고, 더 오래된 것은 건너뛰어 `lost()`에 더한다. 그래서 빠른 입력(100 Hz 자세)과 느린 입력(30 Hz 영상)을 둘 다 `each`에 두면, 빠른 입력의 밀린 프레임이 depth에 닿은 뒤로는 실행마다 depth 주기만큼 묵은 프레임이 짝지어지고 나머지는 `lost()`에 쌓인다. 빠른 입력은 `latest`에 둔다.
- `latest` 입력은 슬롯 하나를 계속 점유하고, 새 프레임으로 바꾸는 순간에는 둘을 점유한다. 콜백에서 `latest` 프레임을 move하면 그 입력은 다음 프레임을 기다린다.
- 콜백에서 move한 프레임은 계속 슬롯을 점유한다. 나머지는 콜백이 반환하면 반납된다. 콜백이 예외를 던지면 그 프레임들은 사용한 것으로 보고, 다음 실행은 그다음 프레임으로 한다.
- 입력은 `each`와 `latest`를 합쳐 2개부터 16개까지다. 입력 수가 이 범위를 벗어나거나, `each`가 비어 있거나, 같은 구독이 두 번 있거나, 콜백이 있는 구독이면 생성자가 `flux::Error`(`Status::InvalidArgument`)를 던진다.
- 입력들은 한 스레드에서 처리되어야 한다. `flux::Executor::add(join, priority)`, `PartitionedExecutor::add(join, group, priority)`, `join.add_to_callback_group(node, group, priority)` 중 하나로 한 번에 넣고, 입력 구독을 따로 넣지 않는다. 입력 구독과 `Join`은 그것을 실행하는 executor보다 오래 살아야 한다.

> **주의:** `key` 없이 `each`에 입력을 둘 이상 두면, 한 입력에서 프레임이 하나 빠진 뒤로는 서로 다른 시점의 프레임이 계속 짝지어진다. 프레임이 빠질 수 있으면 `key`를 지정한다.

### 번호로 짝짓기

`flux::JoinOptions`에 `key`를 지정하면 `Join`이 번호(stamp나 순번)가 가까운 프레임끼리 한 세트로 묶는다. 두 영상을 stamp로 묶고, 한쪽이 오지 않으면 50 ms 뒤에 온 것만으로 실행하는 예다.

```cpp doc:cpp_join_by_key
flux::Subscription left(*node, "left/image", 4, nullptr, {}, Image::kFingerprint);
flux::Subscription right(*node, "right/image", 4, nullptr, {}, Image::kFingerprint);
const auto print = [](const char * name, const flux::Frame & frame) {
  if (frame) {
    std::cout << name << ": width " << Image::View(frame).width() << '\n';
  } else {
    std::cout << name << ": missing\n";
  }
};
const auto on_images = [&print](std::vector<flux::Frame> & frames) {
  print("left", frames[0]);
  print("right", frames[1]);
};

flux::JoinOptions options;
options.key = flux::stamp_of<Image>;
options.tolerance = 10ms;
options.timeout = 50ms;
flux::Join join({left, right}, on_images, options);

flux::Executor ex;
ex.add(join);
ex.spin();
```

| 필드 | 기본값 | 뜻 |
| --- | --- | --- |
| `key` | 없음 | 프레임의 번호를 반환하는 함수. `std::nullopt`를 반환하면 그 프레임을 버린다 |
| `tolerance` | 0 | 한 세트로 묶는 번호의 차이. 0이면 번호가 같은 프레임끼리만 묶는다 |
| `timeout` | -1 ns | 한 세트를 기다리는 시간. 음수이면 제한이 없다 |

`flux::stamp_of<Adapter>`는 header의 stamp를 나노초로 반환하는 `key`다. 어댑터에 `std_msgs/Header header`가 있어야 한다. header를 읽지 못하거나 stamp가 음수인 프레임은 버린다. 번호는 입력마다 커져야 한다.

순번으로 묶으려면 순번을 반환하는 함수를 `key`에 지정한다. 발행자가 aux에 8 bytes 순번을 쓴 경우의 예다.

```cpp doc:cpp_join_count
const auto count_of = [](const flux::Frame & frame) -> std::optional<std::uint64_t> {
  std::uint64_t count = 0;
  if (frame.aux().size() != sizeof(count)) {
    return std::nullopt;
  }
  std::memcpy(&count, frame.aux().data(), sizeof(count));
  return count;
};

flux::JoinOptions options;
options.key = count_of;
options.timeout = 50ms;
```

한 세트는 가장 작은 번호부터 `tolerance`까지의 프레임이다. 모든 입력이 아래 중 하나가 되면 콜백을 실행하고, 빠진 입력의 자리에는 빈 `Frame`을 넘긴다.

| 입력의 상태 | 처리 |
| --- | --- |
| 세트에 드는 프레임이 왔다 | 콜백에 넘긴다 |
| 세트보다 큰 번호의 프레임이 왔다 | 빠진 것으로 보고 기다리지 않는다. 받은 프레임은 다음 세트에 쓴다 |
| 발행자가 없거나 종료됐다(강제 종료 포함) | 기다리지 않는다 |
| 아무것도 오지 않았다 | 세트의 첫 프레임이 발행된 시점부터 `timeout`까지 기다린다 |

- `tolerance`는 입력 사이의 stamp 차이보다 크고 발행 주기의 절반보다 작게 둔다. 더 크면 서로 다른 주기의 프레임이 한 세트가 되거나, 다음 주기의 프레임이 늦은 프레임으로 버려진다.
- 이미 실행한 세트의 프레임이 늦게 오면 콜백에 넘기지 않고 버린다.
- 기다리는 동안 발행자가 종료되면 `Join`은 종료를 알아챌 때까지 기다린다. 알아채기까지 200 ms 정도 걸리고, 그 전에 `timeout`이 지나면 `timeout`에 실행한다. 다음 세트부터는 기다리지 않는다.
- 모든 입력의 번호가 작은 값으로 돌아가면(bag 반복 재생 등) 새 번호로 짝을 짓는다. 그 전환에서 먼저 온 프레임 몇 개는 늦은 프레임으로 처리되어 버려진다.
- 한 입력의 번호만 작은 값으로 돌아간 경우에는 마지막 세트보다 앞선 나머지 입력에 발행자가 없으면 새 번호로 짝을 짓는다. 발행자가 모두 종료된 뒤 일부만 재시작한 경우다. 첫 프레임 하나는 늦은 프레임으로 버려진다. 나머지 입력의 발행자가 이전 번호를 계속 발행하고 있으면, 돌아간 번호의 프레임은 마지막 세트의 번호를 넘기 전까지 늦은 프레임이다.
- 기다리는 동안 온 프레임은 링에서 기다린다. 입력 구독의 QoS depth를 `timeout`을 발행 주기로 나눈 값보다 크게 둔다.
- `key`가 버린 프레임과 늦어서 버린 프레임은 `lost()`에 더하지 않고 [`stats()`](#실행-기록)의 `no_key`와 `late`에 더한다.
- `key`는 `latest`와 함께 쓸 수 없다. 함께 지정하거나, `tolerance`가 음수이거나, `key` 없이 `tolerance`나 `timeout`을 지정하면 생성자가 `flux::Error`(`Status::InvalidArgument`)를 던진다.

> **주의:** 발행자가 순번을 0부터 세면, 그 발행자만 재시작했을 때 짝이 맞지 않는다. 다른 입력의 번호를 따라잡을 때까지 그 입력의 프레임은 버려지고, 세트마다 `timeout`까지 기다린다. 발행자가 따로 재시작할 수 있으면 stamp로 묶거나 재시작해도 이어지는 번호를 쓴다.
>
> **주의:** 번호가 다시 시작할 수 있으면(bag 반복 재생 등) `timeout`을 지정한다. 한 입력의 새 번호가 온 뒤에 다른 입력의 이전 번호 프레임이 오면, `timeout`이 없는 `Join`은 이전 번호의 짝을 계속 기다려 더 실행되지 않는다.

### 결과가 없는 프레임 알리기

입력을 받았지만 결과를 만들지 못한 노드(계산 실패, 시간 부족)가 아무것도 발행하지 않으면, `Join`은 그 이유를 알 수 없어 `timeout`까지 기다린다. 그 노드가 입력의 stamp만 채운 메시지를 발행하면 기다리지 않고 바로 실행한다.

```cpp doc:cpp_publish_no_result
const Image::View input(frame);
Image::Builder b = Image::build__(*pub);
b.set__header__stamp(input.header__sec(), input.header__nanosec());
if (flux::faulted(b.commit__())) {
  RCLCPP_ERROR(node->get_logger(), "image not published");
}
```

콜백은 빈 `Frame`과 내용이 없는 메시지를 구분한다.

```cpp doc:cpp_join_no_result
const auto state = [](const flux::Frame & frame) {
  if (!frame) {
    return "missing";
  }
  return Image::View(frame).data().empty() ? "no result" : "result";
};
```

- 그 토픽의 다른 구독자도 이 메시지를 받으므로, 내용이 없는 메시지를 처리해야 한다.
- 물체 목록처럼 비어 있는 것이 정상인 결과는 이 방법으로 구분되지 않는다. 메시지에 성공 여부를 적는 필드를 둔다.
- 콜백이 예외를 던져 끝나는 노드는 이 메시지를 발행하지 못한다. 예외를 콜백 안에서 잡고 발행한다. `commit_after_callback`을 켠 발행자는 예외가 콜백 밖으로 나가면 그 콜백의 발행을 버린다.

### 실행 기록

`join.stats()`는 `Join`을 만든 뒤로 센 값을 `flux::JoinStats`로 반환한다. executor가 그 `Join`을 실행하는 중에도 어느 스레드에서든 부를 수 있다.

```cpp
const flux::JoinStats stats = join.stats();
```

| 필드 | 세는 것 |
| --- | --- |
| `sets` | 실행한 세트 수. `key`가 없으면 콜백을 실행한 수다 |
| `timed_out` | 발행자가 있는 입력이 빠진 채 `timeout`이 지나 실행한 세트 수 |
| `without_publisher` | 발행자가 없어서 세트에서 뺀 입력 수. 한 세트에서 입력마다 1이다 |
| `late` | 이미 실행한 세트의 프레임이라 버린 수 |
| `no_key` | `key`가 `std::nullopt`를 반환해 버린 프레임 수 |

- `key`가 없는 `Join`은 `sets`만 센다.
- 콜백이 예외를 던진 세트도 실행한 세트로 센다.
- 실제 센서 파이프라인에서는 `timed_out`과 `late`를 지켜본다. `timed_out`은 콜백이 일부 입력만으로 실행된 수이고 `late`는 늦게 온 프레임을 버린 수인데, 둘 다 `lost()`에 들지 않아 다른 곳에서는 보이지 않는다.

## 오류

생성자와 설정 함수의 실패는 `flux::Error`(`std::runtime_error`)를 던진다. `status()`가 이유(`flux::Status`)를 반환한다. 잘못된 사용(실행 중인 executor에 `add`, 두 스레드가 한 구독을 동시에 사용, executor가 처리하는 구독의 take, fork한 자식의 take 등)은 `std::logic_error`다. publish, loan, commit, take는 결과를 반환값으로 알린다.

| `status()` | 뜻 |
| --- | --- |
| `Status::InvalidArgument` | 잘못된 인자(이름, QoS, 슬롯 수 등) |
| `Status::Mismatch` | 채널이 이 요청과 맞지 않는다. 로드한 `libflux_ffi`의 ABI 버전이 헤더와 다른 경우에도 이 값이다 |
| `Status::NotReady` | 아직 발행자가 없다 |
| `Status::PublisherExists` | 같은 채널의 발행자가 이미 있다 |
| `Status::SubscribersFull` | 구독 프로세스 자리가 모두 찼다 |
| `Status::Unsupported` | 이 호스트에서 지원하지 않는다(GPU 경로 없음, Linux 5.16 미만이거나 seccomp가 막은 `futex_waitv`, `spin_some()` 등) |
| `Status::Callback` | 콜백이 실패했다 |
| `Status::Io` | 시스템 호출이 실패했다 |
| `Status::InUse` | 다른 스레드가 같은 객체를 사용 중이다 |
| `Status::BufferTooSmall` | 출력 버퍼가 작다 |

- `flux::Status`는 값이 늘어날 수 있다. `switch`에 모르는 값의 처리를 둔다.

## 채널 목록

```cpp doc:cpp_enumerate
for (const flux::Topic & t : flux::enumerate_topics()) {
  const flux::ChannelStats s = flux::read_channel_stats(t.signpost);
  std::cout << t.key << ": " << (s.live ? "up" : "down") << ", " << t.endpoints.size()
            << " endpoints\n";
}
```

목록에는 현재 사용자가 접근 가능한 채널만 나온다. 읽기만 하므로 대상 프로세스에 영향이 없다. 같은 정보를 `flux` 명령이 보여 준다([cli.md](cli.md)). `ChannelStats::storage_kind`는 슬롯 데이터의 위치이고, 0은 공유 메모리, 1은 GPU 메모리(`DeviceHandle`, [gpu.md](gpu.md)), 2는 이미지 슬롯이다.

`flux::ros_type_of(fingerprint)`(`flux/schemas.hpp`)는 그 fingerprint에 해당하는 설치된 ROS 메시지 타입의 이름(예: `sensor_msgs/msg/Image`)을 `std::optional<std::string>`으로 반환하고, 없으면 `std::nullopt`다. GPU 메모리 채널의 fingerprint(`flux::gpu::fingerprint`)도 그 타입의 이름을 반환한다. 부를 때마다 설치된 타입을 읽으므로, 여러 번 찾을 때는 `flux::Schemas`를 한 번 만들어 쓴다. Python `flux.ros_type_of`와 같다.
