# 메시지 타입과 어댑터

타입 없이 배열(dtype, shape, bytes)을 보내는 것도 가능하다. ROS 메시지 구조를 사용하려면 `.msg`에서 어댑터를 생성한다. 어댑터는 메시지를 슬롯 안에 평평한 배치로 쓰고 읽는다. 직렬화가 없고, 배열 필드는 슬롯을 직접 가리킨다.

## 어댑터 만들기

메시지 패키지에서 `.msg`를 골라 `flux_generate_adapters()`에 넘긴다. 패키지의 일반 ROS interface 생성은 바뀌지 않는다.

```cmake
find_package(rosidl_default_generators REQUIRED)
find_package(flux_gen REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/Cloud.msg" DEPENDENCIES std_msgs geometry_msgs)
flux_generate_adapters(msg/Cloud.msg)
```

```xml
<buildtool_depend>flux_gen</buildtool_depend>
<exec_depend>flux_py</exec_depend>  <!-- 생성된 Python 모듈이 flux를 import한다 -->
```

메시지마다 파일 네 개가 생긴다.

| 파일 | 이름 |
| --- | --- |
| `include/<pkg>/flux/<snake>.hpp` | `<pkg>::flux_msg::<Msg>` |
| `<pkg>_flux/<snake>.py` | `<pkg>_flux.<snake>.<Msg>`. 메시지 패키지가 만든 어댑터는 `<pkg>_flux.<Msg>`로도 import된다. 표준 메시지(`flux_std_adapters`)의 `sensor_msgs_flux` 등은 namespace 패키지라 `sensor_msgs_flux.image.Image`처럼 모듈로 import한다 |
| `include/<pkg>/flux/<snake>_ros.hpp` | ROS 메시지 객체와 변환하는 `msg_to_frame()`, `frame_to_msg()`, `flux::RosAdapter<<pkg>::msg::<Msg>>` |
| `<pkg>_flux/<snake>_ros.py` | 같은 함수의 Python 판과 `MESSAGE`(rclpy 메시지 클래스) |

- ROS 쪽 두 파일은 같은 패키지가 그 메시지를 `rosidl_generate_interfaces()`에 먼저 넘긴 경우에만 생긴다. rosidl 메시지 타입을 include하거나 import하는 것은 이 두 파일뿐이다.
- 최상위에 1바이트 원소의 `data` 배열(`uint8[]`, `byte[]`, `int8[]`)이 있는 메시지는 ROS 쪽 파일에 `msg_to_frame_without_data()`와 `frame_to_msg_without_data()`도 생긴다. `data`를 빼고 복사하며, `frame_to_msg_without_data()`는 받은 메시지의 `data`를 그대로 둔다.
- `flux::RosAdapter<<pkg>::msg::<Msg>>::type`은 `<pkg>::flux_msg::<Msg>`다(`flux/ros_adapter.hpp`). ROS 타입만 아는 코드(flux_wrapper)가 이것으로 어댑터를 찾는다. ROS 쪽 헤더를 include하지 않은 타입에는 `type`이 없다.
- 생성된 C++ 헤더는 `flux/channel.hpp`를 include하므로, 어댑터를 사용하는 쪽이 `flux_cpp`를 링크한다. 메시지 패키지 자신은 `flux_cpp`에 빌드 의존하지 않는다.
- 같은 패키지의 target이 어댑터를 include하려면 `${PROJECT_NAME}_flux_adapters`를 링크한다. 다른 패키지에서는 메시지 패키지의 `${<pkg>_TARGETS}`를 링크한다. 어댑터 헤더가 rosidl 헤더와 같은 include 경로에 설치되기 때문이다.
- fingerprint에는 중첩된 타입을 펼친 모양까지 반영되고, 중첩된 `.msg`를 고치면 그것을 사용하는 어댑터가 다시 생성된다.
- 발행 쪽과 구독 쪽 어댑터가 다른 `.msg`에서 생성되면 fingerprint가 달라 다른 채널이 된다. 오류는 발생하지 않는다.

ROS 쪽 두 파일의 함수는 두 언어에서 이름과 인자 순서가 같다. 다른 점은 아래와 같다.

| C++ `<snake>_ros.hpp` | Python `<snake>_ros.py` |
| --- | --- |
| `frame_to_msg(v, m)`은 `m`에 쓰고, `frame_to_msg(v)`는 새 메시지를 반환한다 | `frame_to_msg(v, m=None)` 하나다. `m`이 없으면 새 메시지를 만들고, 두 경우 모두 그 메시지를 반환한다. `frame_to_msg_without_data()`도 같다 |
| `flux::RosAdapter<<pkg>::msg::<Msg>>`가 ROS 타입에서 어댑터를 찾는다 | 없다. 어댑터 모듈을 import한다 |
| 없다. ROS 타입은 `<pkg>::msg::<Msg>`다 | `MESSAGE`가 rclpy 메시지 클래스다 |

### flux 없이도 빌드되는 메시지 패키지

flux_wrapper를 쓰는 드라이버의 메시지 패키지처럼 flux 없이도 빌드되어야 하면, 어댑터 생성을 flux_wrapper와 같은 조건(빌드 시 `ENABLE_FLUX=1`)으로 둔다. 조건이 거짓이면 flux를 찾지 않고 일반 메시지 패키지가 된다.

```cmake
rosidl_generate_interfaces(${PROJECT_NAME} "msg/Cloud.msg" DEPENDENCIES std_msgs)
if("$ENV{ENABLE_FLUX}" STREQUAL "1")
  find_package(flux_gen REQUIRED)
  flux_generate_adapters(msg/Cloud.msg)
endif()
```

```xml
<buildtool_depend condition="$ENABLE_FLUX == 1">flux_gen</buildtool_depend>
<exec_depend condition="$ENABLE_FLUX == 1">flux_py</exec_depend>
```

## 표준 메시지

`flux_std_adapters`는 설치된 `.msg`에서 아래 타입의 어댑터를 한 벌 생성하므로, 각 패키지에서 따로 생성하지 않는다. 같은 타입을 여러 패키지가 생성하면 C++ 정의가 둘이 되고, Python 모듈은 경로에서 앞선 하나만 보인다.

| 패키지 | 타입 |
| --- | --- |
| `sensor_msgs` | `CameraInfo`, `CompressedImage`, `Image`, `Imu`, `LaserScan`, `PointCloud2` |
| `stereo_msgs` | `DisparityImage` |
| `nav_msgs` | `OccupancyGrid`, `Odometry` |

```cpp
#include "sensor_msgs/flux/image.hpp"      // sensor_msgs::flux_msg::Image
#include "sensor_msgs/flux/image_ros.hpp"  // msg_to_frame, frame_to_msg
#include "flux_std_adapters/ros.hpp"       // 위 모든 타입의 ROS 쪽 헤더
```

```python
from sensor_msgs_flux.image import Image
from sensor_msgs_flux.image_ros import frame_to_msg, msg_to_frame
```

## 어댑터가 제공하는 것

| C++ | Python | 뜻 |
| --- | --- | --- |
| `kFingerprint` | `FINGERPRINT__` | Publisher와 Subscription에 넘기는 fingerprint |
| `kTypeName` | `TYPE_NAME__` | `pkg/Name` |
| `kGpuData` | `GPU_DATA__` | 최상위에 1바이트 원소의 `data` 배열이 있다. 그 타입은 `data`를 payload로, 나머지 필드를 aux로 보내는 GPU 메모리 채널([gpu.md](gpu.md))로도 다니고, 도구가 그 채널을 이 타입으로 읽는다 |
| `View` | `View` | 받은 프레임을 복사 없이 읽는다 |
| `Builder` | `Builder` | loan한 슬롯에 복사 없이 쓴다 |
| `build__(publisher)` | `build__(publisher)` | 슬롯을 loan해 `Builder`를 반환한다 |
| `View::size__()`, `budget__()` | `View.size__`, `budget__` | 프레임의 bytes 수와, 필드가 가리킬 수 있는 bytes 수(프레임과 그 arena) |
| `Builder::ok__()`, `size__()` | `Builder.ok__`, `size__` | 들어가지 않은 필드가 있었는지와, 지금까지 쓴 bytes 수 |
| `View::ok__()` | 없다 | Python `View`는 읽지 못한 필드에서 예외를 던지고 상태를 남기지 않는다([받는 쪽의 검사](#받는-쪽의-검사)) |
| 없다 | `View.copy__()` | 프레임을 해제한 뒤에도 읽는 사본([python.md](python.md#생성-메시지-사용)). C++는 `Frame`을 보유하거나, `flux::Schemas`의 `Type::inline_arena`로 arena의 필드까지 자기 버퍼에 복사해 `View(data, size)`로 읽는다 |
| 원소 클래스 `<Field>Elem`, `<Field>ElemBuilder`의 `kStride`, `kAlign` | `STRIDE__`, `ALIGN__` | 원소 하나의 크기와 정렬 |
| `.msg`의 상수 | `.msg`의 상수 | 같은 이름의 상수 |

- Python에서는 메시지 이름의 클래스(`Image`)가 C++ struct와 같은 이름을 갖는다. 모듈의 이름도 같다.
- 생성된 이름 가운데 필드가 아닌 것에는 `__`가 붙는다(`ok__`, `alloc__x`, `x__size`, `TYPE_NAME__`). `.msg`의 필드와 상수 이름에는 `__`가 올 수 없으므로 겹치지 않는다. C++ 상수(`kFingerprint`)는 필드(소문자)나 `.msg` 상수(대문자)와 겹칠 수 없어 `__`가 없다.

사용 예는 [cpp.md](cpp.md#생성-메시지-사용)와 [python.md](python.md#생성-메시지-사용)에 있다.

## 접근자 규칙

아래 표는 `.msg`가 다음과 같은 경우의 접근자다.

```text
std_msgs/Header header
uint32 width
float32[] x
float64[9] m
string label
string[] tags
geometry_msgs/Point[] pts
geometry_msgs/Pose pose
```

| `.msg` | C++ View | Python View | C++ Builder | Python Builder |
| --- | --- | --- | --- | --- |
| `uint32 width` | `v.width()` | `v.width` -> `int`(실수는 `float`, rclpy와 같다) | `b.set__width(n)` | `b.width = n` |
| `float32[] x` | `v.x()` -> `Span<const float>` | `v.x` -> ndarray | `b.alloc__x(n)` -> `Span<float>` | `b.alloc__x(n)` -> ndarray |
| `float64[9] m` | `v.m()` -> `Span` | `v.m` -> ndarray | `b.m()` -> `Span` | `b.m` -> ndarray |
| `string label` | `v.label()` -> `string_view` | `v.label` -> `str` | `b.set__label(s)` | `b.label = s` |
| `string[] tags` | `v.tags__size()`, `v.tags(i)` | `v.tags` -> list | `b.alloc__tags(n)`, `b.set__tags(i, s)` | `b.tags = [...]` |
| `Point[] pts` | `v.pts__size()`, `v.pts(i).x()` | `v.pts[i].x` | `b.alloc__pts(n)[i].set__x(v)` | `b.alloc__pts(n)[i].x = v` |
| `Pose pose` | `v.pose__position__x()` | `v.pose__position__x` | `b.set__pose__position__x(v)` | `b.pose__position__x = v` |
| `Header header` | `v.header__sec()`, `v.header__nanosec()`, `v.header__frame_id()` | `v.header__stamp`(튜플), `v.header__frame_id` | `b.set__header__stamp(s, ns)`, `b.set__header__frame_id(f)` | `b.set__header__stamp(s, ns)`, `b.header__frame_id = f` |

- 중첩된 메시지는 이름을 `__`로 이어 펼친다. `pose.position.x`는 `pose__position__x`다. ROS 필드 이름에는 `__`가 올 수 없으므로(rosidl 규칙) 펼친 이름끼리 겹치지 않는다. 최상위의 `std_msgs/Header`와 `builtin_interfaces/Time` 필드는 시각을 한 번에 읽는 접근자가 따로 있다(C++ `header__sec()`, `stamp__sec()`, Python `header__stamp`, `stamp__stamp`). 더 깊은 곳의 Header는 다른 메시지처럼 펼친다(`target__header__frame_id`).
- 가변 배열은 `alloc__<name>(n)`이 arena에 할당한다. 길이가 0이거나 arena가 비활성화되어 있으면 슬롯에 할당한다([concepts.md](concepts.md#arena)). 반환한 자리에 바로 쓰면 복사가 없다. 호출 순서는 상관없다.
- 고정 길이 배열은 `alloc__` 없이 바로 쓴다.
- 길이가 1인 고정 길이 배열 `T[1]`도 `T[N]`과 같은 접근자를 갖는다. C++는 원소 하나의 `Span`, Python은 길이 1의 ndarray를 반환하고, 필드 `T`처럼 값 하나를 반환하지 않는다.
- 숫자 가변 배열은 `alloc_device__<name>(n)`으로 GPU에서 쓰고 `<name>__device`(C++는 `<name>__device()`)로 GPU에서 읽는 것도 가능하다([gpu.md](gpu.md#생성-메시지의-gpu-필드)).
- 슬롯과 arena 모두 자리가 모자라면(arena가 비활성화되었거나 가득 찬 경우) C++ `alloc__`은 빈 `Span`을 반환하고, 그 뒤 `Builder`는 `false`, `commit__()`은 발행 없이 `TooLarge`를 반환한다.
- Python 접근자와 `frame_to_msg()`는 문자열을 첫 NUL에서 자른다. rclpy도 같다. C++ `View` 접근자는 쓰인 bytes를 그대로 반환한다.
- C++ 이름이 C++ 키워드와 겹치면 끝에 `_`를 추가한다. Python은 Python 키워드만 피한다. 메시지 이름 `View`, `Builder`는 사용 불가능하다.
- 메시지 배열의 `alloc__<name>(n)`은 C++에서 `size()`와 `[i]`를 가진 배열을, Python에서 `len()`과 `[i]`를 가진 열을 반환한다. 받는 쪽의 `v.pts__size()`와 `v.pts(i)`도 Python에서는 `len(v.pts)`와 `v.pts[i]`다.
- `as_tensor__()`(tensor 메시지)는 두 언어 모두 함수다. 부를 때마다 새 결과를 만든다.

## 받는 쪽의 검사

받는 쪽은 다른 프로세스가 쓴 프레임을 검사하고, 길이나 위치를 담은 칸이 프레임 밖을 가리키면 읽지 않는다.

| 대상 | 잘못된 프레임을 만난 경우 |
| --- | --- |
| C++ `View` | `ok__()`를 `false`로 고정하고, 그 뒤 접근자는 빈 값을 반환한다. 읽은 뒤 `ok__()`를 확인한다 |
| Python `View` | `flux.wire.WireError`를 던진다 |
| `frame_to_msg()` | C++는 `std::runtime_error`, Python은 `WireError`를 던진다. 고정 길이 배열의 길이가 틀리면 C++는 `std::length_error`, Python은 `ValueError`다 |

## 생성 불가능한 메시지

아래 모양의 필드가 있는 메시지는 어댑터 생성이 실패해 빌드가 멈춘다. 이런 메시지는 일반 ROS 토픽으로 보낸다.

| 모양 | 이유 |
| --- | --- |
| `bool[]` | 가변 bool 배열은 지원하지 않는다. `uint8[]`을 사용한다. 고정 길이 `bool[N]`은 가능하다 |
| `T[<=N]` | 상한 있는 배열은 지원하지 않는다. `T[]`를 사용한다. `string<=N`은 상한을 무시하고 받는다 |
| `wstring` | 지원하지 않는다 |
| `@optional` 필드 | 지원하지 않는다 |
| `T[N]`에서 N > 65536 | `T[]`를 사용한다 |
| 자기 자신을 포함하는 타입, 필드가 없는 중첩 타입 | 펼치기가 불가능하다 |
| 고정 길이 배열과 중첩 메시지를 펼친 필드가 4096개를 넘는 메시지 | 고정 길이 배열의 중첩을 줄이거나 `T[]`를 사용한다 |

슬롯 하나의 최대 크기는 4 GiB이고, 배열 하나의 최대 원소 수는 2^32-1개다. 슬롯 안의 부분(고정 필드와 메시지 자신의 문자열)은 발행자의 `slot_size`가, arena에 저장한 부분(배열과 메시지 배열)은 arena 크기(최대 16 GiB)가 상한이다.

## 라이브러리가 만든 버퍼 보내기

라이브러리가 반환한 버퍼(디코더 출력, `std::vector`)는 보통 슬롯으로 한 번 복사한다. 그 버퍼를 arena에서 만들게 하면 복사 없이 필드로 넘긴다.

```cpp
std::vector<std::uint8_t> pixels;
{
  flux::ArenaScope scope;  // 이 스레드의 할당이 arena로 간다
  pixels = decode(jpeg);
}
auto b = sensor_msgs::flux_msg::Image::build__(pub);
b.adopt__data(std::move(pixels));  // arena에 있으면 복사 없이 필드가 된다
```

```python
with flux.arena_scope():
    pixels = decode(jpeg)  # numpy 배열
b = Image.build__(pub)
b.adopt__data(pixels)
```

- 프로세스를 `LD_PRELOAD=libflux_heaphook.so`로 시작해야 하고(flux_ffi와 같은 `lib`에 설치된다), arena가 켜져 있어야 한다([concepts.md](concepts.md#arena)의 `FLUX_ARENA_BYTES`). 둘 중 하나라도 아니면 C++ `ArenaScope::open()`은 `false`, Python `with flux.arena_scope() as opened`의 `opened`는 `False`이고, 아무것도 바뀌지 않는다.
- scope 안에서는 그 스레드의 모든 할당(`malloc`, `new`, numpy 배열)이 arena로 가므로, 버퍼를 만드는 호출만 감싼다. arena가 가득 차면 일반 힙으로 간다.
- numpy는 1024 B 미만의 배열에 전에 해제한 버퍼를 다시 쓴다. 그런 배열은 scope 안에서 만들어도 arena 밖에 있을 수 있고, `adopt__<name>`이 복사한다.
- `adopt__<name>`은 기본 타입 가변 배열 필드에 있다. 버퍼가 arena에 없으면 복사하고 `false`를 반환한다. Python은 C-contiguous이고 원소 크기가 필드와 같은 numpy 배열만 받는다.
- 넘긴 버퍼는 프레임이 소유한다. 그 슬롯에 다음 프레임을 쓸 때 C++ 컨테이너를 지우고 Python 배열의 참조를 해제한다.
- preload한 프로세스는 모든 `malloc`에 검사가 하나 더해진다.

## tensor 메시지

DLPack `DLTensor`의 필드만 가진 메시지는 tensor 메시지로 다룬다(`tensor_msgs/ExperimentalTensor`, Lyrical). 패키지 이름은 보지 않으므로 같은 필드를 가진 메시지도 tensor 메시지가 된다.

```text
uint8 dtype_code
uint8 dtype_bits
uint16 dtype_lanes
int64[] shape
int64[] strides
uint64 byte_offset
uint8[] data
```

| 언어 | View | Builder |
| --- | --- | --- |
| Python | `as_tensor__()`는 numpy view다. numpy에 없는 dtype(bf16, fp8)은 `flux.wire.Tensor`(`shape`, `strides`, `dtype`, `.bits`, `__dlpack__`)다. View 자체도 `__dlpack__`을 제공한다 | `alloc_tensor__(dtype, shape)`. dtype은 numpy dtype이나 DLPack 이름(`"bfloat16"`, `"float8_e4m3fn"` 등)이다 |
| C++ | `as_tensor__()`는 `flux::wire::Tensor`(첫 원소 포인터, `DlType`, shape, strides)다. `as<T>()`는 dtype이 `T`인 경우에만 포인터를 반환한다 | `alloc_tensor__(DlType, shape)`는 `void *`, `alloc_tensor__<T>(shape)`는 `Span<T>`를 반환한다 |

- strides는 원소 단위이고 비어 있으면 C-contiguous다. 범위 안이면 음수 stride도 받는다. C++ `Tensor::strides`와 Python `flux.wire.Tensor.strides`는 프레임의 값 그대로다. numpy view의 `strides`는 numpy대로 bytes 단위다.
- 모든 원소가 `data` 안에 있어야 하고, 첫 원소가 원소 크기에 맞게 정렬되어 있어야 한다. 어기면 Python은 `WireError`, C++는 빈 결과와 `ok__() == false`다.
- 받는 dtype은 정수와 부호 없는 정수 8~64-bit, float 16, 32, 64-bit, complex 64, 128-bit, bool 8-bit, bfloat16, float8 계열이다.
- `Builder`는 `data`를 64 B 경계에 정렬한다.
- GPU 구독(`device="cuda"`)의 `Frame`을 View에 넘기면 `__dlpack__`이 GPU 텐서를 제공한다. data가 arena에 있어도 같다([gpu.md](gpu.md)).
