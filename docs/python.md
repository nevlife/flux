# Python 사용법

`flux_py`는 rclpy 노드에서 사용하는 Python 모듈 `flux`다. 받은 프레임은 `flux.Frame`이고, `frame.array`가 공유 메모리를 가리키는 읽기 전용 numpy 배열이다. 채널, 슬롯, 전달 규칙은 [concepts.md](concepts.md)에 있다.

## 패키지 설정

`flux_py`는 빌드 시의 numpy에 맞춰 컴파일된다. numpy 2로 빌드하면 numpy 1.x와 2.x 모두에서 사용 가능하다. numpy 1.x(Jazzy 기본)로 빌드하면 numpy 2에서 import되지 않는다.

```xml
<exec_depend>flux_py</exec_depend>
<exec_depend>flux_std_adapters</exec_depend>  <!-- sensor_msgs_flux 같은 표준 메시지 어댑터를 사용하는 경우 -->
```

이 문서의 예제가 사용하는 import다.

```python
import threading

import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

import flux
from sensor_msgs_flux.image import Image  # flux_std_adapters의 어댑터
```

`create_publisher`, `create_subscription`의 첫 인자는 rclpy 노드다. 토픽 이름은 `node.resolve_topic_name()`으로 해석한다.

## 발행

```python doc:py_publish
pub = flux.create_publisher(node, "image")

pixels = np.zeros((480, 640, 3), np.uint8)
p = pub.publish(pixels)
if flux.faulted(p):
    node.get_logger().error(f"publish: {p}")
```

```python
flux.create_publisher(node, topic, *, fingerprint=flux.NO_SCHEMA, slot_size=0, slot_count=0,
                      memory="default", max_subscribers=16, device="cpu", stream=None,
                      fence_timeout=None, mirror_to_ros=False, mirror_qos=None, aux_size=0, alloc="arena",
                      max_slot_size=0, max_slot_count=0,
                      alloc_on_subscriber=False, image_slots="auto", image_encoding="",
                      image_width=0, image_height=0, growth="power_of_two",
                      commit_after_callback=False, concurrent_publish=True)
```

- `node`와 `topic`은 C++ `flux::create_publisher`의 앞 두 인자와 같다. 그 뒤의 인자는 이름으로만 받는다. `fence_timeout`, `mirror_to_ros`, `mirror_qos`는 C++에서 생성한 뒤 호출하는 `set_fence_timeout()`, `mirror_to_ros(qos)`에 해당하고, `fingerprint`와 이 셋 말고는 C++ `PublisherOptions`의 필드와 이름이 같다. C++가 enum으로 받는 값(`alloc`, `growth`, `device`, `memory`, `image_slots`, `image_encoding`)은 문자열로 받는다. `flux.Publisher(node, topic, ...)` 생성자도 같은 인자를 받는다.
- 기본값은 C++와 같고, 모듈 상수 `flux.DEFAULT_SLOT_SIZE`, `flux.DEFAULT_SLOT_COUNT`, `flux.DEFAULT_MAX_SUBSCRIBERS`, `flux.UNTYPED_SLOT_SIZE`, `flux.SLOT_STRING_BYTES`로도 읽기 가능하다.
- `publish(array)`는 numpy 배열이나 `bytes`를 dtype, shape와 함께 슬롯에 한 번 복사한다.
- 같은 채널에 실행 중인 발행자가 있으면 생성자가 `flux.Error`(`status`는 `Status.PUBLISHER_EXISTS`)를 던진다.
- `alloc="slot"`인 발행자와 GPU 메모리 채널 발행자가 해제되는 시점에 flux가 그 채널의 슬롯을 추가하거나 슬롯 크기를 바꾸는 중이면, 해제는 그 작업이 끝날 때까지 기다린다. 뜻은 C++와 같다([cpp.md](cpp.md#발행)).
- `mirror_qos`는 `mirror_to_ros=True`일 때 ROS 2 토픽의 QoS다. rclpy `QoSProfile`이나 depth를 받는다. `None`이면 C++ `mirror_to_ros()`처럼 `flux_bridge`와 같은 규칙으로 그 토픽의 ROS 2 구독자가 요청한 reliability와 durability를 depth 1로 따른다([ros2_tools.md](ros2_tools.md#발행자의-ros-2-mirror)).
- `fence_timeout`은 초 단위 `float`이고 `None`이면 상한이 없다. 0 이하는 `flux.InvalidArgument`다. 뜻은 [gpu.md](gpu.md#대기-상한과-해제-방식)에 있다.
- `stream`은 직접 만든 CUDA 스트림을 담은 `flux.Stream`이고, `device`보다 우선한다. `None`이면 `device`를 따른다. 구독에서도 같다([gpu.md](gpu.md#python)).
- `growth`는 `"power_of_two"`, `"best_fit"`, `"static"` 중 하나이고 뜻은 C++ `flux::Growth`와 같다([concepts.md](concepts.md#발행자와-슬롯)).
- `commit_after_callback=True`이면 flux 구독과 `Join`의 콜백 안에서 한 발행을 그 콜백이 반환할 때 발행한다. 뜻은 C++와 같다([cpp.md](cpp.md#콜백이-끝난-뒤-발행)). rclpy가 실행하는 콜백(타이머, ROS 구독)은 flux가 범위를 열지 않으므로, `flux.callback_scope`로 연다.
- `concurrent_publish`(기본 `True`)는 여러 스레드가 한 발행자에서 동시에 발행하게 한다. 뜻은 C++와 같다([concepts.md](concepts.md#스레드)). `publish()`는 GIL 없이 복사하므로, `False`인 발행자에서는 그동안 다른 스레드가 한 `publish()`가 `Published.IN_USE`를, `loan()`이 `None`을 반환한다.

```python
@flux.callback_scope
def on_timer():
    pub.publish(pixels)


with flux.callback_scope():
    pub.publish(pixels)
```

- 범위가 끝날 때 붙잡아 둔 프레임을 발행하고, 예외로 끝나면 버린다. flux 구독의 콜백 안에서 열면 그 콜백의 범위에 더해진다.
- 넘칠 때, 실패할 때, 여러 토픽일 때의 동작은 C++와 같다([cpp.md](cpp.md#콜백이-끝난-뒤-발행)).
- `dropped`, `slot_size`, `topic_name`, `signpost_name`, `subscriber_count`는 속성이다. `subscriber_count`의 뜻은 C++와 같다([cpp.md](cpp.md#발행)).

`publish()`가 받는 배열은 다음과 같다.

| 배열 | 결과 |
| --- | --- |
| dtype `uint8`~`uint64`, `int8`~`int64`, `float16`, `float32`, `float64` | 발행 |
| 그 밖의 dtype(`bool`, `complex64` 등) | `TypeError` |
| 8차원 초과 | `Published.TOO_LARGE` 반환 |
| GPU 배열 | `TypeError`. loan을 사용한다([gpu.md](gpu.md)) |
| `bfloat16` | `loan(shape, "bfloat16")`로 loan한다. ml_dtypes가 필요하다 |

`publish()`의 결과는 `flux.Published`다. `bool(p)`는 `OK`인 경우에만 참이고, `flux.faulted(p)`는 `OK`도 `BACKPRESSURE`도 아닌 경우에 참이다. 값의 뜻은 C++와 같다([cpp.md](cpp.md#발행)). `str(p)`는 C++ `flux::to_string(p)`와 같은 문자열이다(`"too large"` 등).

## loan으로 슬롯에 직접 쓰기

```python doc:py_loan
loan = pub.loan((1024, 3), "float32")
if loan is not None:
    loan.array[:] = 0.0
    loan.commit()
```

- `loan(shape=None, dtype="uint8")`은 빈 슬롯이 없으면 `None`을 반환한다. shape를 생략하면 슬롯 전체를 `uint8`로 loan한다. 슬롯보다 큰 shape는 `ValueError`다.
- `loan.array`는 슬롯을 가리키는 쓰기 가능한 numpy 배열이고, commit이나 abort 후에는 읽기 전용이 된다. 생성된 `Builder`가 내준 배열(`alloc__`, 고정 길이 배열)도 `commit__()` 뒤에는 읽기 전용이다. 다만 그 전에 만들어 둔 slice는 numpy가 따로 쓰기 가능 표시를 들고 있어 막지 못한다. commit 뒤에는 쓰지 않는다. 읽지도 않는다. commit 뒤의 슬롯은 발행자가 다음 프레임에 다시 쓰므로, 들고 있던 배열에서 다음 프레임의 값이나 쓰는 도중의 값이 읽힌다.
- `commit(nbytes=None)`은 `flux.Published`를 반환한다. 1차원 loan은 `nbytes`로 줄여 발행 가능하다. 실패한 commit(`TOO_LARGE`)도 loan을 끝낸다.
- `resize(nbytes)`는 1차원 loan의 길이를 loan한 길이 안에서 `nbytes`로 바꾼다. 그 뒤에 건네는 `array`, `__cuda_array_interface__`, `__dlpack__`과 `commit()`이 그 길이를 쓴다. 이미 건넨 배열의 길이는 그대로다. loan한 길이를 넘거나 원소 크기의 배수가 아니면 `ValueError`다.
- commit하지 않은 `Loan`이 사라지거나 `abort()`를 호출하면 프레임은 발행되지 않는다.
- `capacity`는 loan한 크기(bytes)다.

발행자를 `aux_size`와 함께 생성하면 aux를 사용 가능하다.

- `loan.aux`는 슬롯의 aux 영역을 가리키는 쓰기 가능한 `uint8` 배열이고, `loan.aux_len`은 프레임이 쓴 길이다. commit 후에는 읽기 전용이 된다.
- 구독 측은 take가 반환한 배열이나 `Frame`을 `flux.aux(frame)`에 넘겨 `aux_len` bytes의 읽기 전용 배열로 읽는다.

## 구독과 executor

```python doc:py_subscribe
def on_frame(frame):
    print(frame.shape, frame.dtype)

sub = flux.create_subscription(node, "image", flux.QoS(), on_frame)

ex = flux.Executor()
ex.add(sub)
ex.add_node(node)
ex.spin()
```

```python
flux.create_subscription(node, topic, qos, callback, *, fingerprint=flux.NO_SCHEMA, memory="default",
                         device="cpu", stream=None, fence_timeout=None, release="wait")
```

- 앞의 네 인자는 C++ `flux::create_subscription`과 같은 순서다. `qos`가 `None`이면 `flux.QoS()`이고, 정수면 그 depth의 QoS다(C++ `QoS(depth)`와 같다). `callback`이 `None`이면 `take()`로 받는다. `callback` 뒤의 인자는 이름으로만 받는다.
- `flux.Subscription(node, topic, callback=None, *, qos=None, ...)` 생성자는 rclpy처럼 `callback`이 `qos` 앞이고, `qos`는 이름으로만 받는다. 나머지 인자는 `create_subscription`과 같다.
- `fence_timeout`은 C++ `set_fence_timeout()`에 해당하고 발행자의 것과 같다([gpu.md](gpu.md#대기-상한과-해제-방식)).
- 콜백과 `take()`는 `flux.Frame`을 준다. `frame.array`는 슬롯을 가리키는 읽기 전용 numpy 배열이다. `np.asarray(frame)`도 같은 배열이고, `bytes(frame)`은 복사본이다. `shape`, `dtype`, `nbytes`, `aux`(aux 바이트)도 읽는다. `frame.stamp_ns`는 header의 stamp(ns)이고, C++ `Frame::stamp_ns()`가 없음을 주는 프레임과 해제한 Frame에서는 `None`이다. `frame.ticket`과 `frame.publish_ns`는 C++ `Frame::ticket()`, `Frame::publish_ns()`와 같은 프레임 번호와 commit 시각(`CLOCK_MONOTONIC`)이고, 해제한 Frame에서는 0이다. `frame.copy_to(dst, at=0)`은 프레임의 바이트 `at`부터 쓰기 가능한 호스트 버퍼 `dst`(numpy 배열, `bytearray` 등)의 크기만큼 복사하고, C++ `Frame::copy_to(at, dst, n)`처럼 범위가 프레임을 넘거나 복사가 실패하면 `False`다. 길이는 버퍼가 정하고, 기본값이 있는 `at`이 뒤에 온다. `bfloat16` 프레임은 bit가 같은 `uint16` 배열로 읽힌다.
- Frame이나 그 배열(과 slice, view)이 남아 있는 동안 구독은 그 슬롯을 점유한다. `frame.release()`나 `with frame:` 블록의 끝에서 Frame은 슬롯을 놓지만, 이미 내준 배열은 자기가 사라질 때까지 슬롯을 점유한다. 콜백 밖에서 쓸 값은 `frame.array.copy()`처럼 복사한다. 동시에 보유 가능한 프레임 수는 QoS `max_borrow`(기본 4)다. 장치 메모리 프레임의 `__cuda_array_interface__`를 한 번이라도 읽으면(`hasattr`로 확인만 해도) `release()`와 `with` 블록의 끝은 슬롯을 놓지 않고, Frame 객체가 사라질 때 놓는다. 받는 쪽이 그 메모리를 언제까지 읽을지 알 수 없기 때문이다([gpu.md](gpu.md)). torch는 `torch.from_dlpack()`으로 받는다.
- CPU 구독의 Frame은 `np.array(frame, copy=..., dtype=...)`의 `copy`와 `dtype`을 numpy의 규칙대로 따른다. `__dlpack__`은 `frame.array`의 것과 같다. 읽기 전용 배열이라서 numpy 2는 DLPack 1.0을 요청한 소비자(`max_version`)에게만 읽기 전용 표시와 함께 내주고, numpy 1.x는 항상 거절한다. GPU 구독의 Frame은 [gpu.md](gpu.md)에 있다.
- `frame.memory`와 `loan.memory`는 메모리 종류, CPU 주소, GPU 주소, 크기를 한 번에 담은 `flux.Memory`다([gpu.md](gpu.md#메모리-정보)).
- QoS에 거절되는 값이 있으면 생성자가 `flux.Error`를 던진다.

### flux.Executor

`flux.Executor`는 flux 구독과 rclpy 노드를 함께 실행한다. 모든 콜백은 `spin()`을 호출한 스레드에서 실행된다.

| 멤버 | 뜻 |
| --- | --- |
| `Executor(rclpy_executor=None)` | 노드를 실행할 rclpy executor를 지정한다. 생략하면 첫 `add_node()`가 `SingleThreadedExecutor`를 생성한다 |
| `add(source, priority=0)` | 콜백이 있는 `Subscription`, `flux.message_filters.Subscriber`, [`Join`](#join)을 추가한다. 콜백이 없는 구독이면 `flux.InvalidArgument` |
| `add_node(node)` | rclpy 노드를 추가한다. C++처럼 spin 중에도 호출 가능하다. flux 구독만 실행하던 spin은 그때부터 rclpy executor로 실행된다 |
| `remove_node(node)` | rclpy의 `remove_node`와 같다. spin 중에도 호출 가능하고, 추가하지 않은 노드는 그대로 둔다. `add()`로 넣은 flux 구독은 C++처럼 계속 실행된다. rclpy가 제거 전의 마지막 대기에서 준비된 것으로 본 콜백은 제거 뒤에 한 번 더 실행될 가능성이 있다. C++(rclcpp)는 그 콜백을 실행하지 않고, 추가하지 않은 노드에는 `std::runtime_error`를 던진다 |
| `spin()` | `cancel()`, 콜백 예외, rclpy context 종료 중 하나가 일어날 때까지 실행한다 |
| `spin_until_future_complete(future, timeout_sec=None)` | rclpy와 같은 이름과 인자다. `spin()`이 끝나는 경우와, rclpy `Future`가 완료되거나 취소된 때, `timeout_sec`초가 지난 때 끝난다. `None`이나 음수는 제한이 없다. 시간 제한은 준비된 일을 한 번 처리한 뒤에 보므로, `timeout_sec=0`도 준비된 콜백을 실행한다. 이미 완료되거나 취소된 `future`면 spin하지 않고 바로 반환하고, 그 전에 호출한 `cancel()`은 다음 spin까지 남는다. 셋 다 C++와 같다 |
| `cancel()` | 어느 스레드, 콜백, signal handler에서든 spin을 끝낸다. 실행 중인 콜백이 반환하면 spin이 끝나고, 그 뒤에 밀려 있던 프레임은 다음 spin이 처리한다. spin 전에 호출하면 다음 `spin()`이 바로 끝난다. C++와 rclcpp의 `cancel()`과 같은 이름이다 |
| `on_callback(hook)` | flux 콜백마다 콜백 대신 `hook(frames, latest, run)`을 부른다([아래](#콜백-감싸기)) |
| `fileno()` | `spin_some()`이 할 일이 있는 동안 읽기 가능한 파일 디스크립터를 반환한다([아래](#이벤트-루프에서-실행)) |
| `spin_some(max_duration_sec=0.0)` | 준비된 flux 콜백을 기다리지 않고 실행하고, 실행한 수를 반환한다([아래](#이벤트-루프에서-실행)) |

- flux 구독만 있으면 executor는 rclpy executor 없이 실행된다. 대기 중에는 GIL을 해제하고, 콜백을 호출할 때와 100 ms마다 GIL을 획득한다.
- 노드가 있으면 helper 스레드가 GIL 없이 프레임을 기다렸다가 rclpy executor에 task를 넣는다.
- rclpy executor로는 `SingleThreadedExecutor`와 `EventsExecutor`가 사용 가능하다. `MultiThreadedExecutor`는 사용하지 않는다. 바쁜 구독이 있으면 다른 스레드가 넣은 task를 늦게 실행하거나 놓치기 때문이다(flux 없이도 재현된다).
- `rclpy_executor`로 넘긴 executor는 `flux.Executor`가 shutdown하지 않는다. 프로세스를 종료하기 전에 호출자가 그 executor의 `shutdown()`을 호출한다. `EventsExecutor`를 shutdown하지 않으면 rclpy context가 해제되지 않아, Cyclone DDS에서 프로세스 종료 중에 SIGSEGV가 발생할 가능성이 있다(flux 없이도 재현된다).
- flux 처리가 한 번에 1 ms를 넘으면 ROS 콜백에 차례를 넘긴다. 우선순위 규칙은 C++와 같다(값이 큰 구독이 먼저, 같으면 한 프레임씩 번갈아).
- 연결할 때 거절된 구독은 로그를 한 번 남기고, 발행자가 재시작할 때까지 executor에서 제외된다. 나머지 구독은 계속 실행된다.
- 커널이 Linux 5.16 미만이거나 seccomp가 `futex_waitv`를 막으면 `flux.Executor()`와 `flux.PartitionedExecutor()` 생성이 `flux.Error`(`Status.UNSUPPORTED`)를 던진다([concepts.md](concepts.md#메모리와-컨테이너)).

### 이벤트 루프에서 실행

asyncio 같은 이벤트 루프가 `spin()` 대신 flux 콜백을 실행하게 한다. 콜백은 루프의 스레드에서 실행된다.

```python
ex = flux.Executor()
ex.add(sub)

loop = asyncio.get_running_loop()
loop.add_reader(ex, ex.spin_some)
```

| 항목 | 동작 |
| --- | --- |
| `fileno()` | 첫 호출이 helper 스레드 하나를 시작하고, 같은 executor는 같은 값을 반환한다 |
| 읽기 가능한 시점 | 프레임이 도착한 경우, `spin_some()`이 프레임을 남기고 끝난 경우, 기다리던 발행자가 시작된 경우다 |
| 프레임이 없는 동안 | 연결된 구독이 있으면 100 ms마다 한 번 읽기 가능해지고, 그 `spin_some()`은 0을 반환한다 |
| `spin_some()` 한 번 | pass 예산(64개)까지 실행한다 |
| `max_duration_sec` | 콜백을 하나 이상 실행한 뒤 이 시간이 지나면 끝난다. `0`은 제한이 없다 |
| 콜백의 예외 | `spin_some()`이 그 예외를 던지고, 다음 프레임은 계속 도착한다 |
| 디스크립터의 수명 | executor가 소멸할 때 닫힌다. 그 전에 `loop.remove_reader(ex)`를 호출한다 |

- rclpy executor나 노드가 있는 `flux.Executor`에서는 `fileno()`와 `spin_some()`이 `flux.UsageError`를 던진다. 디스크립터는 flux 구독의 일만 알린다.
- `spin()` 중에 호출한 `fileno()`와 `spin_some()`은 `flux.UsageError`를 던진다.
- `fileno()`를 호출한 executor의 `add_node()`는 `flux.UsageError`를 던진다.
- fork한 자식 프로세스에서는 executor를 새로 생성한다.
- C++ `flux::Executor`는 디스크립터를 제공하지 않고, `spin_some()`은 예외를 던진다.

## executor 없이 읽기

```python doc:py_take
sub = flux.create_subscription(node, "image", flux.QoS(), None)
```

```python doc:py_take_frames
while (frame := sub.take()) is not None:
    print("frame of", frame.nbytes, "bytes")
    del frame
frame = sub.take_blocking(0.1)
```

- `take()`는 아직 받지 않은 가장 오래된 프레임을 반환하고, 없으면 `None`이다.
- 루프의 `del frame`(또는 `frame.release()`)은 필수다. 변수가 앞 프레임을 점유한 채로 `take()`를 계속 호출하면 점유한 프레임이 쌓이고, `max_borrow`(기본 4)개가 되면 `None`이 나온다.
- executor가 처리하는 구독의 `take()`와 `take_blocking()`은 `flux.UsageError`를 던진다. executor가 그 구독을 처음 처리한 뒤부터다.

`take_blocking(timeout_sec=None)`은 프레임이 도착할 때까지 GIL을 해제하고 기다린다. 초 단위이고 `None`이나 음수이면 무한히 기다린다(rclpy의 `timeout_sec`과 같다). 발행자가 아직 없으면 발행자도 기다린다.

| 경우 | 결과 |
| --- | --- |
| 음수 timeout | 끝없이 기다린다 |
| timeout 경과, 노드 context 종료 | `None` |
| view를 `max_borrow`만큼 점유한 상태 | `None` |
| 대기 중 Python signal handler가 예외를 낸 경우(Ctrl-C의 `KeyboardInterrupt` 등) | 대기를 멈추고 그 예외를 낸다 |

구독의 상태 속성은 어느 스레드에서든 읽기 가능하다.

| 속성 | 뜻 |
| --- | --- |
| `attached` | 발행자의 세그먼트에 연결된 상태 |
| `lost` | 받지 못한 프레임 수. 재시작과 관계없이 누적한다 |
| `refused` | 빈 결과의 이유별 수(`flux.Refused`, [qos.md](qos.md)) |
| `attach_generation` | 재연결마다 바뀌는 번호 |
| `resizes` | 발행자가 슬롯을 키워 새 공유 메모리로 옮겨 간 횟수([concepts.md](concepts.md#발행자와-슬롯)) |
| `slot_size`, `slot_count`, `aux_size` | 연결된 발행자의 슬롯 크기, 개수, aux 크기. 연결 전에는 0이다 |
| `refusal` | 발행자가 연결을 거절한 이유. 거절되지 않았으면 빈 문자열이다 |
| `qos`, `topic_name`, `signpost_name`, `has_callback` | 생성 시 정한 값. `has_callback`은 콜백을 주고 생성했는지다(C++ `has_callback()`) |

- `sub.require_publisher_slots(n)`은 슬롯이 `n`개보다 적은 발행자를 거절한다. executor에 넣기 전에 호출한다. C++와 같다.
- 생성한 뒤에 연결되는 발행자가 구독을 거절하면 take는 `None`을 반환하고 `refusal`이 이유를 담는다. 발행자가 재시작할 때까지 다시 붙지 않는다. C++와 같다.

## QoS

```python doc:py_qos
qos = flux.QoS(depth=4, replay=2, max_borrow=2)
sub = flux.create_subscription(node, "cmd", qos, None)
```

생략한 필드는 기본값이다. 값의 뜻은 [qos.md](qos.md)에 있다.

## 생성 메시지 사용

`.msg`에서 생성한 어댑터 모듈은 `FINGERPRINT__`, `View`, `Builder`를 제공한다. 생성 방법과 접근자 규칙은 [messages.md](messages.md)에 있다.

```python doc:py_adapter_publish
pub = flux.create_publisher(node, "image", fingerprint=Image.FINGERPRINT__)

b = Image.build__(pub)
if b:
    stamp = node.get_clock().now().to_msg()
    b.set__header__stamp(stamp.sec, stamp.nanosec)
    b.header__frame_id = "camera"
    b.height = 480
    b.width = 640
    b.encoding = "rgb8"
    b.step = 640 * 3
    b.alloc__data(480 * 640 * 3)[:] = 0
    if flux.faulted(b.commit__()):
        node.get_logger().error("image not published")
```

`build__(pub)`가 슬롯을 loan하고, `Builder`가 필드를 그 슬롯에 직접 쓴다. 빈 슬롯이 없으면 `Builder`는 거짓이고, 필드에 쓴 값은 버려지며, `commit__()`은 `BACKPRESSURE`를 반환한다.

받은 프레임은 `View`로 읽는다.

```python doc:py_adapter_read
img = Image.View(frame)
print(img.width, img.height, img.encoding, img.data.shape)
```

배열 필드(`img.data`)는 슬롯을 가리키는 읽기 전용 numpy 배열이다. 프레임이 스키마와 맞지 않으면 접근자가 `flux.wire.WireError`를 던진다.

프레임을 해제한 뒤에도 읽으려면 `copy__()`로 복사한다. 반환값은 복사본을 읽는 `View`이고, 필드는 원래 `View`와 같은 방식으로 읽는다.

```python
kept = Image.View(frame).copy__()
```

- `copy__()`는 슬롯 밖(arena)에 있는 필드까지 복사한다. 메시지 타입의 필드 정보는 설치된 `.msg`에서 읽으므로, 그 타입의 패키지가 `AMENT_PREFIX_PATH`에 설치되어 있어야 한다. 프로세스에서 처음 부를 때 설치된 `.msg`를 읽는다.
- `bytes(frame)`이나 numpy 복사(`np.array(frame.array)`)는 슬롯만 복사한다. 그 복사본으로 만든 `View`에서 arena에 있는 필드를 읽으면 `flux.wire.WireError`다. arena의 그 자리는 이미 다른 프레임이 사용했을 수 있기 때문이다.

ROS 메시지 객체가 이미 있으면 `<pkg>_flux.<name>_ros` 모듈의 함수로 변환한다. 필드 전체를 복사한다.

```python
from sensor_msgs_flux.image_ros import frame_to_msg, msg_to_frame
```

```python doc:py_ros_bridge_publish
b = Image.build__(pub)
msg_to_frame(msg, b)
if flux.faulted(b.commit__()):
    node.get_logger().error("image not published")
```

```python doc:py_ros_bridge_read
copy = frame_to_msg(Image.View(frame))
```

ROS 2 노드도 같은 토픽을 구독해야 하면 발행자를 `mirror_to_ros=True`로 생성해 같은 이름의 ROS 2 토픽에도 발행한다([ros2_tools.md](ros2_tools.md#발행자의-ros-2-mirror)).

### 콜백 감싸기

`on_callback(hook)`은 C++ `flux::Executor::on_callback`과 같다([cpp.md](cpp.md#콜백-감싸기)). executor는 flux 구독, `Join`, `flux.message_filters.Subscriber`의 콜백 대신 `hook(frames, latest, run)`을 부르고, 훅이 `run()`을 부르면 콜백이 실행된다.

```python doc:py_on_callback
def hook(frames, latest, run):
    consumed = frames[: len(frames) - latest]  # a Join's latest inputs left out
    stamps = [s for f in consumed if f is not None and (s := f.stamp_ns) is not None]
    print("oldest stamp", min(stamps, default=0), "ns")
    run()  # the callback, once

ex = flux.Executor()
ex.add(sub)
ex.on_callback(hook)
ex.spin()
```

- `frames`는 콜백이 받는 프레임의 목록이다. 구독은 1개, `Join`은 콜백과 같은 순서의 입력 전부이고, 빠진 입력은 `None`이다.
- `latest`는 `frames` 끝의 몇 개가 `Join`의 `latest` 입력인지다. C++와 같다.
- `run()`은 한 번, 훅을 부른 스레드에서, 훅이 실행되는 동안 부른다. 두 번째 호출, 다른 스레드의 호출, 훅이 반환한 뒤의 호출은 `flux.UsageError`다. 부르지 않으면 콜백은 실행되지 않고 프레임은 콜백이 실행된 것처럼 반납된다.
- 훅이나 콜백의 예외는 콜백의 예외처럼 `spin()`을 끝내고, 붙잡아 둔 프레임은 발행되지 않는다.
- rclpy 콜백에는 프레임이 없으므로 훅을 거치지 않는다.
- spin 중에는 `flux.UsageError`, `None`과 두 번째 훅은 `flux.InvalidArgument`다.

## PartitionedExecutor

`flux.PartitionedExecutor`는 flux 구독을 넣은 콜백 그룹마다 스레드 하나, 노드마다 rclpy 스레드 하나를 생성한다.

```python doc:py_partitioned
def on_frame(frame):
    print(threading.current_thread().name, frame.nbytes, "bytes")

def name_thread():
    threading.current_thread().name = "camera"

camera = MutuallyExclusiveCallbackGroup()
sub = flux.create_subscription(node, "image", flux.QoS(), on_frame)

ex = flux.PartitionedExecutor()
ex.add(sub, camera)
ex.add_node(node)
ex.on_thread_start(camera, name_thread)
ex.spin()
```

| 멤버 | 뜻 |
| --- | --- |
| `add(source, group, priority=0)` | 구독, `flux.message_filters.Subscriber`, [`Join`](#join)을 그룹에 추가한다. Reentrant 그룹은 `flux.InvalidArgument`다 |
| `add_node(node)` | 노드의 ROS 엔티티를 그 노드의 스레드에서 실행한다. spin 중에 호출하면 그 노드의 스레드가 시작된 뒤 반환한다. 노드의 ROS 엔티티가 flux 구독을 넣은 그룹이나 Reentrant 그룹에 있으면 스레드를 시작하지 않고 `flux.InvalidArgument`를 낸다 |
| `remove_node(node)` | 노드의 스레드를 멈추고 join한 뒤 반환하고, 그 노드의 `on_thread_start(unit, init)` 등록을 지운다. 추가하지 않은 노드는 rclpy의 `remove_node`처럼 그대로 둔다. 그 노드의 스레드 안에서 호출하면 `flux.UsageError`다. 그룹 스레드는 계속 실행된다. rclpy 콜백 그룹은 노드에 속하지 않으므로 그룹 스레드가 어느 노드의 것인지 정해지지 않기 때문이다 |
| `on_thread_start(unit, init)` | 그룹이나 노드의 스레드가 실행되기 전에 `init()`을 그 스레드에서 호출한다 |
| `on_thread_start(init)` | 모든 스레드가 실행되기 전에 `init(node, group)`을 그 스레드에서 호출한다. 그룹 스레드는 `(None, group)`, 노드 스레드는 `(node, None)`을 받는다. `on_thread_start(unit, init)`의 훅보다 먼저 실행된다. 하나만 설정 가능하다 |
| `on_callback(group, hook)` | flux 구독을 넣은 rclpy 그룹 스레드의 [`on_callback`](#콜백-감싸기)이다. 그룹마다 하나이고, 그룹이 아니면 `TypeError`, flux 구독이 없는 그룹이면 `spin()`이 `flux.InvalidArgument`로 거절한다. 노드 스레드는 rclpy 콜백만 실행하므로 받지 않는다 |
| `on_callback(make)` | 자기 훅이 없는 그룹마다, 그 그룹의 스레드에서 thread-start 훅보다 먼저 `make(None, group)`을 호출한다. 반환한 훅이 그 그룹의 훅이고, `None`이면 훅이 없다. 노드 스레드에서는 호출하지 않는다. 하나만 설정 가능하다 |
| `add_sync_group(*inputs)` | 한 synchronizer의 입력들을 알린다. 입력은 모두 flux 입력이고 한 그룹에 있어야 한다 |
| `spin()` | 어느 스레드에서든 첫 오류가 발생하면 모든 스레드를 멈추고 그 오류를 여기서 낸다 |
| `cancel()` | 어느 스레드에서든 spin을 끝낸다 |

- flux 구독을 넣은 그룹에 ROS 엔티티(구독, 타이머, 서비스 등)가 있으면 `spin()`이 거절한다. rclpy executor에는 엔티티를 그룹 단위로 넣는 것이 불가능해서, 그 엔티티가 노드의 스레드에서 실행되어 그룹의 상호 배제가 깨지기 때문이다.
- 노드의 ROS 엔티티가 Reentrant 그룹에 있으면 C++처럼 거절한다(`flux.InvalidArgument`). `spin()`이 시작할 때, spin 중의 `add_node()`, spin 중에 그런 엔티티가 생긴 때다. 마지막 경우는 `spin()`이 그 오류로 끝난다. 노드 스레드 하나가 그 콜백을 차례로 실행하게 되고, 같은 그룹의 다른 콜백을 기다리는 콜백은 교착하기 때문이다. `create_rate()`가 만드는 타이머는 예외다. rclpy가 노드의 Reentrant 그룹에 넣지만 event를 세울 뿐이고, C++에는 같은 타이머가 없다.
- flux 입력과 ROS 입력이 섞인 synchronizer는 `flux.Executor`로 실행한다.
- Python에는 overload가 없으므로 C++의 두 `on_thread_start`와 두 `on_callback`은 인자 수로 구별한다. 인자 하나는 모든 스레드나 모든 그룹의 훅이다. 그 훅이 호출 가능한 값이 아니면 `TypeError`, `None`이거나 두 번째이면 `flux.InvalidArgument`다. 네 형태 모두 spin 중에는 `flux.UsageError`다.
- `add()`, `on_thread_start()`, `on_callback()`, `add_sync_group()`이 `spin()`의 시작과 겹치면, C++처럼 `flux.UsageError`로 거절되거나 그 spin에 반영된다.
- 훅의 예외는 콜백의 예외와 같이 모든 스레드를 멈추고 `spin()`에서 다시 낸다.
- 모든 스레드가 GIL 하나를 나눠 쓰므로 Python 콜백은 동시에 실행되지 않는다. 노드 스레드는 rclpy 콜백을 하나 실행할 때마다, GIL을 기다리는 그룹 스레드가 있으면 그 스레드에 GIL을 넘긴다. 그래서 쉬지 않고 콜백을 실행하는 노드 옆에서도 그룹 스레드가 프레임을 받고 반납한다.

## 여러 토픽 묶기

[`Join`](#join)은 stamp나 순번으로 묶고, 한쪽이 오지 않아도 온 것만으로 실행한다. [message_filters](#message_filters)는 모든 토픽의 프레임이 모인 세트만 넘기고, ROS 토픽도 함께 묶는다. 고르는 기준은 [cpp.md](cpp.md#여러-토픽-묶기)에 있다.

## message_filters

```python
import message_filters
from flux.message_filters import Subscriber
```

```python doc:py_message_filters
def on_pair(left, right):
    print("pair at", left.header.stamp.sec, left.view().width, right.view().width)

left = Subscriber(node, Image, "left/image", 10)
right = Subscriber(node, Image, "right/image", 10)
sync = message_filters.ApproximateTimeSynchronizer([left, right], 10, 0.01)
sync.registerCallback(on_pair)

ex = flux.Executor()
ex.add(left)
ex.add(right)
ex.spin()
```

- `Subscriber(node, adapter, topic, queue_size, qos=None)`의 `queue_size`는 synchronizer나 Cache의 큐 크기다. 어댑터가 C++의 템플릿 인자 자리에 들어간 것 말고는 C++ `Subscriber<Adapter>(node, topic, queue_size, qos)`와 같은 순서다. `qos`에는 depth 정수도 받는다.
- 큐에는 `StampedFrame`이 들어간다. `StampedFrame`은 `frame`(슬롯을 점유한 배열), `header`(stamp, `frame_id`), `view()`(어댑터의 `View`)를 가진다.
- `Subscriber`는 `max_borrow`를 `queue_size + 1` 이상으로 올리고, 슬롯이 `queue_size`개 이하인 발행자는 거절한다. 거절은 생성자에서 연결하는 경우 `flux.Error`이고, executor 아래에서는 로그를 한 번 남기고, 발행자가 재시작할 때까지 그 입력을 제외한다.
- 어댑터에 `std_msgs/Header header`가 없으면 생성자가 `TypeError`를 낸다.
- header를 읽지 못하거나 stamp가 음수인 프레임은 넘기지 않고 `unreadable`로 센다. `forwarded`는 넘긴 프레임 수다.

## Join

```python
flux.Join(each, callback, *, latest=(), key=None, tolerance_sec=0.0, timeout_sec=None)
flux.stamp_of(adapter)

# 영상마다 한 번, 그때의 가장 새 자세와 함께
flux.Join([image], on_image_and_pose, latest=[pose])
```

`flux.Join`은 콜백 없이 만든 구독 여러 개에 콜백 하나를 붙인다. `each`의 프레임이 언제 실행할지를 정하고, `latest`는 그때의 최신 값을 더한다. 둘 다 구독의 목록을 받는다. 콜백은 프레임의 목록 하나를 받는다. 목록에는 `each`의 순서로, 이어서 `latest`의 순서로 프레임이 들어 있다. `callback` 뒤의 인자는 이름으로만 받고, C++ `flux::JoinOptions`의 필드와 순서와 기본값의 뜻이 같다. 시간은 초 단위 `float`이고 이름이 `_sec`로 끝난다. `timeout_sec`의 `None`은 C++ `timeout`의 기본값인 음수와 같이 제한이 없다는 뜻이다.

- 실행 조건, `key`가 없으면 stamp를 비교하지 않는 것, 슬롯 점유, 빠른 `each` 입력의 프레임이 `lost`에 쌓이는 것, 콜백이 예외를 내면 그 프레임들을 사용한 것으로 보는 것은 C++와 같다([cpp.md](cpp.md#join)).
- `tolerance_sec`이 음수이거나, `key` 없이 `tolerance_sec`이나 0 이상의 `timeout_sec`을 넘기거나, `key`를 `latest`와 함께 넘기면 `flux.InvalidArgument`다. `key`가 반환한 값이 범위 밖이거나 `stamp_of`의 어댑터에 header가 없으면 `TypeError`다.
- `latest` 입력에는 새 프레임이 올 때까지 같은 `Frame` 객체를 넘긴다.
- 입력은 `each`와 `latest`를 합쳐 2개부터 16개까지다. 입력 수가 이 범위를 벗어나거나, `each`가 비어 있거나, 같은 구독이 두 번 있거나(`each`와 `latest`에 하나씩 있는 경우 포함), 콜백이 있는 구독이면 `flux.InvalidArgument`, `flux.Subscription`이 아닌 입력이나 호출할 수 없는 `callback`은 `TypeError`다.
- `Executor.add(join, priority=0)`나 `PartitionedExecutor.add(join, group, priority=0)`로 넣고, 입력 구독을 따로 넣지 않는다.

> **주의:** `key` 없이 `each`에 입력을 둘 이상 두면, 한 입력에서 프레임이 하나 빠진 뒤로는 서로 다른 시점의 프레임이 계속 짝지어진다. 프레임이 빠질 수 있으면 `key`를 지정한다.

### 번호로 짝짓기

`key`를 지정해 두 영상을 stamp로 묶고, 한쪽이 오지 않으면 50 ms 뒤에 온 것만으로 실행하는 예다. 콜백이 받는 목록에는 빠진 입력의 자리에 `None`이 들어 있다.

```python doc:py_join_by_key
def on_images(frames):
    for name, frame in zip(("left", "right"), frames, strict=True):
        print(name, "missing" if frame is None else Image.View(frame).width)

left = flux.Subscription(node, "left/image", fingerprint=Image.FINGERPRINT__)
right = flux.Subscription(node, "right/image", fingerprint=Image.FINGERPRINT__)
join = flux.Join(
    [left, right], on_images, key=flux.stamp_of(Image), tolerance_sec=0.01, timeout_sec=0.05
)

ex = flux.Executor()
ex.add(join)
ex.spin()
```

| 인자 | 기본값 | 뜻 |
| --- | --- | --- |
| `key` | `None` | 프레임의 번호를 0 이상의 `int`로 반환하는 함수. `None`을 반환하면 그 프레임을 버린다 |
| `tolerance_sec` | `0.0` | 한 세트로 묶는 번호의 차이(초). 나노초로 반올림한 값을 번호와 비교한다. 0이면 번호가 같은 프레임끼리만 묶는다 |
| `timeout_sec` | `None` | 한 세트를 기다리는 시간(초). `None`이거나 음수이면 제한이 없다 |

`flux.stamp_of(adapter)`는 header의 stamp를 나노초로 반환하는 `key`다. `tolerance`는 입력 사이의 stamp 차이보다 크고 발행 주기의 절반보다 작게 둔다. 기다리지 않는 경우, 늦은 프레임, 발행자가 재시작했을 때의 동작은 C++와 같다([cpp.md](cpp.md#번호로-짝짓기)).

순번으로 묶으려면 순번을 반환하는 함수를 `key`에 지정한다. 발행자가 aux에 8 bytes 순번을 쓴 경우의 예다.

```python doc:py_join_count
def count_of(frame):
    if frame.aux.nbytes != 8:
        return None
    return int(frame.aux.view(np.uint64)[0])

join = flux.Join([left, right], on_frames, key=count_of, timeout_sec=0.05)
```

입력을 받았지만 결과를 만들지 못한 노드는 입력의 stamp만 채운 메시지를 발행한다. 그러면 `Join`이 `timeout`까지 기다리지 않는다. 주의할 점은 C++와 같다([cpp.md](cpp.md#결과가-없는-프레임-알리기)).

```python doc:py_publish_no_result
image = Image.View(frame)
b = Image.build__(publisher)
b.set__header__stamp(*image.header__stamp)
b.commit__()
```

```python doc:py_join_no_result
def state(frame):
    if frame is None:
        return "missing"
    return "result" if len(Image.View(frame).data) else "no result"
```

### 실행 기록

속성 `join.stats`는 센 값을 `flux.JoinStats`로 준다. C++ `Join::stats()`에 해당하고, 필드의 이름과 순서는 C++의 `flux::JoinStats`와 같다. executor가 그 `Join`을 실행하는 중에도 어느 스레드에서든 읽을 수 있다.

```python
stats = join.stats
print(stats.sets, stats.timed_out, stats.late)
```

| 필드 | 세는 것 |
| --- | --- |
| `sets` | 실행한 세트 수. `key`가 없으면 콜백을 실행한 수다 |
| `timed_out` | 발행자가 있는 입력이 빠진 채 `timeout`이 지나 실행한 세트 수 |
| `without_publisher` | 발행자가 없어서 세트에서 뺀 입력 수. 한 세트에서 입력마다 1이다 |
| `late` | 이미 실행한 세트의 프레임이라 버린 수 |
| `no_key` | `key`가 `None`을 반환해 버린 프레임 수 |

- executor에 넣기 전에는 모두 0이다. 값은 그 `Join`을 마지막으로 넣은 executor에서 센 것이고, 넣을 때 0부터 센다. `PartitionedExecutor`는 `spin()`마다 `Join`을 다시 넣으므로 그 `spin()`부터 센다.
- `key`가 없는 `Join`은 `sets`만 센다. 콜백이 예외를 낸 세트도 실행한 세트로 센다.
- 실제 센서 파이프라인에서는 `timed_out`과 `late`를 지켜본다. `timed_out`은 콜백이 일부 입력만으로 실행된 수이고 `late`는 늦게 온 프레임을 버린 수인데, 둘 다 `lost`에 들지 않아 다른 곳에서는 보이지 않는다.

## 오류

flux가 던지는 예외는 모두 `flux.Error`의 하위 클래스이고 `status` 속성(`flux.Status`, 잘못된 사용은 `None`)이 있다. 잘못된 타입의 인자만 Python 관례대로 `TypeError`다.

| 예외 | 발생 경우 |
| --- | --- |
| `flux.Error`(`Exception`) | 채널이 거절했다. `status` 값의 뜻은 C++와 같다([cpp.md](cpp.md#오류)) |
| `flux.InvalidArgument`(`flux.Error`, `ValueError`) | 잘못된 인자(슬롯보다 큰 loan, `device`, `memory`, `fence_timeout`, `release` 값 등). `status`는 `INVALID_ARGUMENT` |
| `flux.UsageError`(`flux.Error`, `RuntimeError`) | 상태가 허락하지 않는 호출. 두 스레드가 한 구독을 동시에 사용, executor가 처리하는 구독의 take, fork한 자식에서 부모의 구독 사용, 해제한 frame이나 끝난 loan의 사용, spin 중의 `add()`, 노드 자신의 스레드에서 부른 `PartitionedExecutor.remove_node()` |
| `flux.WireError`(`flux.Error`, `ValueError`) | 어댑터의 `View`가 스키마와 맞지 않는 프레임을 읽었거나 `Builder`의 쓰기가 슬롯을 넘었다 |
| `TypeError` | 받지 않는 dtype, 콜백이 아닌 값 |
| `OverflowError` | `Builder`의 정수 필드에 범위를 넘는 값을 넣었다 |

## 채널 목록

```python doc:py_enumerate
for t in flux.enumerate_topics():
    s = flux.read_channel_stats(t.signpost)
    print(t.key, "up" if s.live else "down", len(t.endpoints), "endpoints")
```

`flux.read_channel_stats()`가 반환하는 `flux.ChannelStats`의 필드는 C++ `flux::ChannelStats`와 같다. `storage_kind`는 슬롯 데이터의 위치이고, 0은 공유 메모리, 1은 GPU 메모리(`DeviceHandle`, [gpu.md](gpu.md)), 2는 이미지 슬롯이다. `flux` 명령의 `storage`와 같은 값이다([cli.md](cli.md)).

`flux.ros_type_of(fingerprint)`는 그 fingerprint에 해당하는 설치된 ROS 메시지 타입의 이름(예: `sensor_msgs/msg/Image`)을 반환하고, 없으면 `None`이다. GPU 메모리 채널의 fingerprint(`flux.gpu_fingerprint`)도 그 타입의 이름을 반환한다. C++ `flux::ros_type_of`와 같다.
