# flux 개념

C++와 Python API에 공통인 규칙이다. 언어별 사용법은 [cpp.md](cpp.md)와 [python.md](python.md)에 있다.

## 채널

채널은 한 호스트 안에서 토픽 이름과 fingerprint로 정해진다. 발행자와 구독자는 두 값이 모두 같아야 연결된다.

| 요소 | 뜻 |
| --- | --- |
| 토픽 이름 | 노드의 namespace와 remap을 적용한 이름. `/robot1` namespace에서 `create_publisher(node, "image")`는 `/robot1/image`다 |
| fingerprint | 메시지 스키마의 64-bit 해시. `flux_gen`이 만든 어댑터의 `kFingerprint`(Python은 `FINGERPRINT__`)를 넘긴다. 타입 없이 배열을 보내면 `kNoSchema`(0)다 |

- ROS 2처럼 한 이름에 fingerprint가 다른 채널이 공존 가능하다.
- 채널은 ROS domain(`ROS_DOMAIN_ID`, 없으면 0)마다 따로다. DDS처럼 domain이 다른 프로세스끼리는 같은 이름이어도 만나지 않고, 목록에도 보이지 않는다. rcl의 init option으로 준 domain은 읽지 않는다.
- 이름은 namespace를 적용한 이름 기준으로 185자까지이고 `A-Z a-z 0-9 _ /`만 사용 가능하다. 넘거나 다른 문자가 있으면 생성자가 `INVALID_ARGUMENT`를 낸다. rclcpp와 rclpy 노드에서는 ROS의 이름 검사가 허용하지 않는 문자를 먼저 거절한다(C++ `rclcpp::exceptions::InvalidTopicNameError`, Python `RCLError`).

채널은 `/dev/shm`에 파일 두 종류를 만든다. 이름의 `/`는 `.`으로 바뀐다. 죽은 프로세스가 남긴 파일은 다음에 시작하는 flux 프로세스가 지운다.

| 파일 | 이름 | 개수 |
| --- | --- | --- |
| signpost | `flux.v<버전>.d<domain>.<이름>.<fingerprint>`, 16 KiB | 채널마다 하나 |
| 세그먼트 | `<signpost>.e<epoch>` | 발행자 시작마다 하나 |

## 발행자와 슬롯

채널마다 발행자는 호스트에 하나다. 두 번째 발행자는 생성자에서 `PUBLISHER_EXISTS`를 받는다.

발행자는 생성 시 같은 크기의 슬롯 `slot_count`개로 링을 만든다.

| 인자 | 기본값 | 뜻 |
| --- | --- | --- |
| `slot_size` | 0 | 슬롯 하나의 크기(bytes). 0이면 생성된 어댑터의 타입은 그 타입의 크기(고정 필드, 문자열 자리 4096 B, arena trailer를 4 KiB 단위로 올림)이고, 타입이 없는 호스트 발행자는 8 MiB다. `Alloc::Slot` 발행자와 GPU 메모리 채널은 4 MiB다. 생성된 어댑터가 아닌 프레임은 이 크기를 초과 불가능하다 |
| `slot_count` | 0 | 링의 슬롯 수. 2 이상. 0이면 슬롯 크기로 상한을 정하고(256 MiB 안에서 최대 256개, 최소 2개), 필요한 만큼 늘린다. `Alloc::Slot` 발행자와 GPU 메모리 채널은 0이면 12개로 시작해 `max_slot_count`까지 늘린다. `max_slot_count` 없이 지정하면 그 수로 고정한다 |
| `max_slot_size`, `max_slot_count` | 0 | `Alloc::Slot` 발행자와 GPU 메모리 채널의 슬롯 크기와 수의 최대. 0이면 16 MiB, 16개다. 직접 지정한 `slot_size`나 `slot_count`가 최대를 넘으면 생성이 실패하고, 0으로 둔 쪽은 최대 이하로 줄인다(`max_slot_count = 8`이면 8개로 시작한다). 슬롯 수는 최대까지 필요한 만큼 늘린다 |
| `growth` | `PowerOfTwo` | `Alloc::Slot` 발행자와 GPU 메모리 채널이 `slot_size`를 0으로 둘 때, 슬롯에 들어가지 않는 프레임을 만나면 슬롯을 키우는 규칙. `PowerOfTwo`는 그 프레임 크기를 2의 거듭제곱으로 올린 크기로, `BestFit`은 4 KiB 단위로 올린 크기로 키우고, `Static`은 키우지 않는다. `max_slot_size`가 상한이다. 아래에 동작이 있다 |
| `max_subscribers` | 16 | 구독 가능한 프로세스 수. 0이면 16, 최대 4096 |
| `aux_size` | 0 | 슬롯마다 있는 aux의 크기(bytes). 최대 32 KiB |

- `slot_count`를 지정하면 링 전체(`slot_size` x `slot_count`)를 생성 시 `/dev/shm`에 예약한다. 0이면 슬롯 9개만 예약하고, 구독자의 depth가 그보다 크거나 모든 슬롯이 점유되면 상한까지 하나씩 예약한다. 늘린 슬롯은 줄이지 않는다. 타입이 없는 호스트 발행자의 기본값은 8 MiB 슬롯으로 72 MiB에서 시작해 최대 256 MiB다. `Alloc::Slot` 발행자와 GPU 메모리 채널은 만들 때 4 MiB 슬롯 12개(48 MiB)를 잡는다. 모든 슬롯이 쓰이고 있으면 그 loan은 실패하고, 별도 스레드가 최대 64 MiB(16개)까지 하나를 더한다. 발행 경로에서는 메모리를 잡지 않는다. `alloc_on_subscriber`를 켜면 만들 때 잡지 않고 구독자가 처음 붙은 뒤에 잡으며, 그 전의 loan은 실패한다. 구독자가 없을 수 있는 토픽이 많은 프로그램이 쓴다. 외장 GPU의 채널은 이때도 슬롯 하나로 시작한다. 공간이 모자라면 생성이 실패하거나 늘리지 않고, 쓰기 도중에는 SIGBUS가 발생하지 않는다.
- 슬롯 키우기(`growth`). 슬롯에 들어가지 않는 프레임의 발행은 `TOO_LARGE`로 실패하고, 그 프레임은 보내지 않는다. 별도 스레드가 큰 슬롯의 공유 메모리를 새로 만들고, 발행자는 그다음 발행이나 loan부터 그 슬롯을 쓴다. 슬롯 수는 바뀌지 않는다. 구독은 발행자가 재시작했을 때처럼 새 공유 메모리로 옮겨 가고, 옮겨 간 횟수를 센다(C++ `resizes()`, Python `resizes`, C `flux_channel_resizes`). 옮기기 전의 공유 메모리에서 아직 받지 않은 프레임은 받지 못하고, 그 수는 `lost`에 든다. 슬롯은 줄이지 않는다. 생성된 어댑터의 Builder는 필드가 슬롯에 들어가지 않으면 실패하면서 필요한 크기를 발행자에게 알린다(C++ `commit__()`이 `TooLarge`, Python은 그 필드를 쓰는 줄의 `WireError`). 새 공유 메모리를 만들지 못하면 한 번 알리고 그 뒤로 키우지 않는다
- 한 프로세스의 구독들은 `max_subscribers` 자리 하나를 공유한다. 자리가 모자라면 구독이 `SUBSCRIBERS_FULL`을 받는다.
- aux는 페이로드와 별도인 호스트 메모리이고, stamp나 크기 같은 작은 헤더를 담는다. GPU 메모리 채널에서도 호스트 메모리이므로 CPU 구독자와 GPU 구독자가 모두 읽는다. 쓴 길이가 `aux_size`를 넘으면 commit이 `TOO_LARGE`를 낸다.
- 프레임은 dtype, shape(8차원까지), bytes로 이루어진다. dtype은 `u8 i8 u16 i16 u32 i32 u64 i64 f16 f32 f64 bf16` 중 하나다. 생성된 어댑터의 프레임은 `u8` 배열이고, 스키마는 fingerprint로 구별한다.

### arena

arena는 발행 프로세스마다 하나 있는 공유 메모리다. 생성된 어댑터의 `Builder`는 가변 필드의 위치를 크기가 아니라 종류로 정한다.

| 가변 필드 | 저장 위치 | 자리가 모자라면 |
| --- | --- | --- |
| 메시지 자신의 문자열(`header.frame_id`, `encoding` 등) | 슬롯, 고정 필드 바로 뒤 | commit이 `TOO_LARGE`를 낸다 |
| 배열, 메시지 배열, 그 원소 안의 문자열과 배열 | arena. 길이 0이면 슬롯 | arena 크기까지 |

프레임에는 arena에 저장한 필드의 위치만 적는다. 그래서 `slot_size`를 메시지의 최대 크기에 맞출 필요가 없다.

| 항목 | 동작 |
| --- | --- |
| 생성 시점 | 배열이 있는 첫 프레임 |
| 크기 | 환경 변수 `FLUX_ARENA_BYTES`(바이트 수). 기본값이자 최대값은 16 GiB이다. 값은 4 KiB 단위로 내림하므로 4096 미만(0 포함)이면 arena를 비활성화한다. 숫자가 아닌 값은 메시지를 남기고 기본값을 쓰고, 최대값보다 큰 값은 최대값으로 줄인다. 프로세스의 모든 발행자가 나눠 쓴다 |
| 공간이 모자라면 | commit이 `TOO_LARGE`를 낸다. SIGBUS는 발생하지 않는다 |
| arena 비활성화 시 | 모든 가변 필드를 슬롯에 저장하고, 슬롯보다 큰 프레임의 commit이 `TOO_LARGE`를 낸다. 타입의 기본 슬롯에는 배열 자리가 없으므로 `slot_size`를 지정한다 |
| 삭제 시점 | 발행 프로세스의 정상 종료. 죽은 프로세스의 arena는 다음 flux 프로세스가 지운다 |

- 블록은 그 슬롯에 다음 프레임을 쓰는 시점에 해제된다. 따라서 채널 하나가 arena에 남기는 프레임은 슬롯 수만큼이다. 점유된 프레임의 블록은 반납 시까지 남는다.
- 발행자를 지우면 점유되지 않은 블록은 즉시 해제되고, 점유된 블록은 발행 프로세스 종료 시까지 남는다.
- 실제 메모리는 블록이 사용하는 만큼만 차지한다. 프레임 크기가 일정하면 처음 `slot_count`개 프레임에서 arena가 커지고, 그 뒤로는 블록이 재사용되어 커지지 않는다. 커지는 프레임의 commit에서는 페이지 폴트가 발생한다. 메모리 정책 `Precommit`이나 `Lock`을 사용하면 그 뒤로는 페이지 폴트가 발생하지 않는다.
- arena가 활성화된 `Builder`는 슬롯의 마지막 71 B를 문자열에 쓰지 않는다.
- 구독 측의 생성된 `View`는 arena를 읽기 전용으로 매핑하고, 구독과 `View`가 모두 사라지면 해제한다.
- 메모리 정책 `Precommit`과 `Lock`은 arena 페이지에도 적용된다. arena는 프로세스에 하나이므로 한 발행자의 요청이 arena 전체에 적용된다. 요청한 발행자를 생성하는 시점에 arena를 만들어 첫 4 MiB에 적용하고, 거절되면 그 발행자의 생성이 실패한다. 그 뒤 arena가 커지다 `RLIMIT_MEMLOCK`을 넘으면, 잠금을 요청하지 않은 발행자의 할당도 실패한다. `alloc`이 `Slot`인 발행자의 요청은 arena에 적용되지 않는다.
- 원시 loan(`loan(dtype, shape)`), GPU 메모리 채널, arena를 만든 부모에게서 fork한 자식은 arena를 사용하지 않는다.
- GPU에서 사용하는 필드는 GPU마다 하나 있는 GPU arena에 저장한다([gpu.md](gpu.md#생성-메시지의-gpu-필드)).

## 전달

전달은 best-effort다. 발행자는 느린 구독자를 기다리지 않는다.

```text
발행 -> [링: slot_count] -> take()가 커서를 이동한다 -> view가 슬롯을 점유한다 -> view 반납
```

- 발행자는 점유되지 않은 슬롯 중 가장 오래된 것에 쓴다. 모든 슬롯이 점유되어 있으면 프레임을 버리고 `Backpressure`를 반환하며, `dropped`가 1 늘어난다.
- 구독자는 슬롯을 복사하지 않고 view로 읽는다. view가 있는 동안 발행자는 그 슬롯에 쓰지 않는다. 한 구독이 동시에 보유 가능한 view 수는 QoS `max_borrow`(기본 4)다.
- 받지 못한 프레임은 그 구독의 `lost`에 더해진다. 수신 규칙은 [qos.md](qos.md)에 있다.

## 시작 순서와 재시작

구독은 발행자보다 먼저 생성 가능하다. 연결 시점은 다음과 같다.

| 경우 | 연결되는 시점 |
| --- | --- |
| 발행자가 이미 있다 | 구독 생성자에서 |
| executor에 넣은 구독 | 발행자가 시작되는 즉시 |
| executor 없이 사용하는 구독 | 다음 take에서 |

- 기본(volatile) 구독은 연결 후 발행된 프레임부터 받는다. 연결 전 링에 있던 프레임도 받으려면 QoS `replay`(transient local)를 사용한다.
- 발행자가 재시작하면 새 세그먼트가 생긴다. 구독은 다음 take나 executor 주기(100 ms)에 새 세그먼트로 재연결된다.
- 이전 세그먼트의 view는 반납 시까지 유효하다.
- 재연결되면 `attach_generation`이 바뀐다. `lost`는 재시작과 관계없이 계속 센다.

## 프로세스가 죽는 경우

- 구독 프로세스가 죽으면 발행자가 그 프로세스가 점유하던 슬롯을 회수한다.
- 발행자가 죽으면 구독은 새 발행자를 기다린다. 점유하던 view는 계속 읽기 가능하다.

## 스레드

- C++와 Python의 발행자는 여러 스레드가 동시에 `publish()`, `loan()`, `commit()`을 호출 가능하다. 다른 스레드의 호출과 겹친 호출은 먼저 온 호출의 반환 시까지 기다린다. rclcpp, rclpy 발행자와 같다.
- 두 스레드가 한 `Subscription`을 동시에 사용하면 거절된다. 구독은 예외를 던진다(C++ `std::logic_error`, Python `flux.UsageError`).
- 순차 사용은 호출마다 스레드가 달라도 가능하다(rclcpp, rclpy의 MultiThreadedExecutor).
- executor가 처리하는 구독에서 직접 `take()`를 호출하면 같은 예외가 발생한다. executor와 사용자가 프레임을 나눠 받게 되기 때문이다.
- 여러 스레드가 각자 모든 프레임을 받으려면 스레드마다 구독을 만든다.

발행자의 동시 발행은 옵션이다(C++ `PublisherOptions::concurrent_publish`, Python `concurrent_publish`, C `flux_channel_set_concurrent_publish`). C++와 Python에서는 기본으로 활성화되어 있고, C ABI에서는 설정 함수를 호출해야 활성화된다.

- 기다리는 스레드의 우선순위는 먼저 온 스레드에 상속된다.
- 프레임은 commit한 순서대로 발행된다.
- `publish()`는 슬롯에 복사하는 동안 다른 스레드의 호출을 기다리게 한다. loan은 채우는 동안 기다리게 하지 않으므로, 큰 프레임을 여러 스레드에서 발행하는 경우 loan을 사용한다.
- 발행자의 접근자(`slot_size()`, `subscriber_count()` 등)도 다른 스레드의 호출의 반환 시까지 기다린다.
- 활성화한 발행자는 호출마다 lock을 획득한다. 스레드 하나로만 발행하는 발행자는 비활성화하면 그 비용이 없다.
- fork한 자식 프로세스에서는 활성화 여부와 관계없이 상속받은 발행자의 발행이 거절된다([fork](#fork)).

비활성화한 발행자는 한 스레드가 사용한다.

- 다른 스레드의 호출과 겹친 `publish()`는 `InUse`를, `loan()`은 빈 loan을 반환하고 그 프레임은 발행되지 않는다.
- commit은 동시 호출을 거절하지 않는다. loan 둘을 두 스레드에서 동시에 commit하면 프레임 하나가 구독자에게 전달되지 않을 가능성이 있다.

## fork

fork한 자식 프로세스에서는 상속받은 채널이 사용 불가능하다. 구독의 `take()`는 예외(C++ `std::logic_error`, Python `flux.UsageError`)를 던지고, 발행은 거절된다. 자식이 새로 만든 발행자와 구독은 정상 동작한다.

자식은 상속받은 loan과 arena의 메모리를 읽기만 한다. 공유 메모리이므로 fork해도 복사되지 않는다.

| 자식이 하는 일 | 결과 |
| --- | --- |
| loan, arena의 배열에 쓰기 | 부모와 구독자의 데이터도 바뀐다. flux는 이 쓰기를 막지 않는다 |
| `libflux_heaphook.so`를 preload한 프로세스에서 arena 버퍼의 `realloc()` | `NULL`을 반환하고 버퍼는 그대로 남는다 |
| 같은 프로세스에서 arena 버퍼의 `free()` | 무시한다 |
| 받은 프레임의 view에 쓰기 | 자식이 `SIGSEGV`로 종료된다 |

내용을 바꾸거나 크기를 늘리려면 자식의 메모리에 복사한다.

부모 프로세스에 스레드가 둘 이상 있으면 예외가 있다. fork하는 순간 다른 스레드가 flux 내부 lock을 보유하고 있으면 자식이 잠긴 lock을 상속받고, 새 발행자나 구독을 생성하거나 사용하는 시점에 멈춘다. flux를 사용 중인 프로세스에서 작업 프로세스를 생성하는 경우에는 fork 직후 exec하거나, Python `multiprocessing`의 `spawn`이나 `forkserver` 방식을 사용한다.

## 신뢰와 권한

- flux는 같은 uid의 프로세스 사이에서 사용한다. 프로세스는 자기 euid가 소유한 signpost와 세그먼트만 매핑한다. 다른 사용자의 채널은 목록에도 나오지 않는다.
- 같은 uid의 프로세스가 공유 메모리를 고의로 변경하는 것은 막지 않는다. 구독자는 프레임을 검사해 깨진 프레임을 건너뛰고(`refused.bad_frame`), 범위 밖을 읽지 않는다.

## 메모리와 컨테이너

| 상황 | 할 일 |
| --- | --- |
| Docker의 `/dev/shm`은 기본 64 MiB라서 타입 없는 기본 채널(처음 72 MiB) 하나도 생성 불가능하다 | `--shm-size`를 채널들의 합보다 크게 설정하거나 `--ipc=host`를 사용한다 |
| 오래 사용하지 않은 슬롯 페이지가 스왑 아웃되어(Jetson의 zram 등) 첫 접근이 느려진다 | 메모리 정책 `Lock`으로 세그먼트를 잠근다(`RLIMIT_MEMLOCK` 필요). 또는 systemd 유닛에 `MemorySwapMax=0`을 설정한다 |
| 첫 발행과 첫 take에서 페이지 폴트가 발생한다 | 메모리 정책 `Precommit`으로 연결 시 페이지를 미리 채운다(Linux 5.14 이상) |

- 메모리 정책은 C++ `flux::MemoryPolicy::Precommit`·`Lock`, Python `memory="precommit"`·`"lock"`, C `FLUX_MEMORY_PRECOMMIT`·`FLUX_MEMORY_LOCK`이다. `Precommit`은 페이지를 만들 때 잡고, `Lock`은 잡은 뒤 RAM에 잠근다. 요청한 대로 되지 않으면 생성이 실패한다.
- Docker 기본 seccomp와 `--ipc` private, host 설정에서 동작을 확인했다. 컨테이너 사이의 채널 공유는 지원하지 않는다.
- executor는 `futex_waitv`(Linux 5.16)로 기다린다. 5.16보다 오래된 커널이거나 seccomp profile이 이 호출을 막으면 executor 생성이 `Unsupported`로 실패한다. 막힌 경우에는 profile에서 허용한다.
