# API 개요

flux의 API는 네 층으로 나뉜다. 이 문서는 개요만 다루고, 함수별 레퍼런스는 소스에서 생성한다.

```text
flux_core (Rust)     공유 메모리 링, discovery, 생존 확인, executor
   |
flux_ffi (C ABI)     flux.h, libflux_ffi.so
   |            \
flux_cpp           flux_py
C++ 래퍼            nanobind 모듈 flux
+ rclcpp 통합        + rclpy 통합
```

| 층 | 사용하는 쪽 | 레퍼런스 |
| --- | --- | --- |
| `flux_cpp` | rclcpp 노드 | Doxygen(`cpp/html`). 사용법은 [cpp.md](cpp.md) |
| `flux_py` | rclpy 노드 | pdoc(`python/flux.html`). 사용법은 [python.md](python.md) |
| `flux_ffi` | 다른 언어 바인딩, C 프로그램 | Doxygen(`cpp/html`의 `flux.h`), rustdoc(`rust/doc/flux_ffi`) |
| `flux_core` | flux 내부. 공개 Rust API가 아니다 | rustdoc(`rust/doc/flux_core`) |

ROS 노드는 `flux_cpp`나 `flux_py`를 사용한다. 두 층이 노드의 이름 해석, context 종료, executor 통합을 담당한다.

## 레퍼런스 생성

```bash
source install/setup.bash          # pdoc이 flux 모듈을 import한다
src/flux/scripts/build_docs.sh     # 출력: src/flux/target/docs (git이 무시한다)
```

| 출력 | 도구 | 내용 |
| --- | --- | --- |
| `rust/doc/flux_core/index.html` | `cargo doc` | Rust core. flux 내부용이고 안정된 API로 약속하지 않는다 |
| `rust/doc/flux_ffi/index.html` | `cargo doc` | C ABI의 Rust 쪽 |
| `cpp/html/index.html` | Doxygen | `flux_cpp/include`의 공개 헤더와 `flux.h`. `flux::detail`은 제외한다 |
| `python/flux.html` | pdoc | `flux`. `flux.wire`와 `flux.message_filters`는 `python/flux/` 아래에 있다 |

- 스크립트의 첫 인자로 출력 디렉터리를 지정한다.
- 필요한 도구는 rustup의 cargo, doxygen, `PYTHON`(기본 `python3`)으로 import 가능한 `pdoc`이다. 다른 실행 파일은 `DOXYGEN`과 `PYTHON`으로 지정한다. 하나라도 없으면 빠진 도구를 출력하고 실패한다.
- pdoc은 rclpy, numpy와 같은 인터프리터에 설치한다. 시스템 패키지가 보이는 가상환경을 사용한다.

```bash
python3 -m venv --system-site-packages ~/venvs/flux-docs
~/venvs/flux-docs/bin/pip install pdoc
PYTHON=~/venvs/flux-docs/bin/python src/flux/scripts/build_docs.sh
```

## C ABI

- 헤더 `flux.h`는 cbindgen이 Rust 소스에서 생성해 저장소에 커밋한다. 빌드에는 cbindgen이 필요하지 않다.
- 공유 라이브러리의 soname은 `libflux_ffi.so.<FLUX_ABI_VERSION>`이고 현재 버전은 8이다. `flux_abi_version()`은 실행 중인 라이브러리의 버전을 반환한다. `flux_cpp`는 처음 사용 시 이 값을 헤더와 비교하고, 다르면 `flux::Error`(`Status::Mismatch`)를 던진다.
- 핸들은 불투명 포인터이고, `_free` 함수에 `NULL`을 넘겨도 된다.
- frame과 loan은 호출자가 마련한 256 B 저장소(`flux_frame`, `flux_loan`)에 담긴다. 0으로 채운 저장소는 빈 상태이고, 값으로 복사하지 않는다. loan 저장소는 commit한 뒤에도 `flux_loan_abort`로 끝낸다. commit한 메모리의 매핑을 그때까지 쥐고 있기 때문이다.
- `size`가 첫 필드인 구조체(`flux_publisher_config`, `flux_source`)는 그 크기까지만 읽는다. `flux_publisher_config_default()`가 채운 값을 고쳐 쓰거나 `size = sizeof(...)`로 둔다. 나중 버전이 필드를 더해도 예전 호출자의 구조체를 읽고, 라이브러리가 모르는 필드가 0이 아니면 `FLUX_UNSUPPORTED`다.
- loan은 `flux_published`로 이유를 돌려준다(빈 슬롯 없음 `BACKPRESSURE`, 구독자 채널 `NOT_PUBLISHER`, 사용 중 `IN_USE`, GPU 고장 `GPU_WEDGED`). take는 `flux_status`로 `FLUX_OK`, `FLUX_NO_FRAME`, `FLUX_IN_USE`를 돌려준다. 두 enum에서 같은 뜻의 값은 같은 번호다.
- 값이 없을 수 있는 접근자는 `bool`을 반환하고 값을 `out`에 쓴다(`flux_frame_image_layout`, `flux_frame_stamp_ns`). `flux_frame_stamp_ns`는 header의 stamp(ns)를 쓰고, 최상위 `std_msgs/Header`가 없는 타입, 짧거나 GPU 메모리에 있는 프레임, 음수 stamp, 빈 frame에서는 `false`를 반환하고 `out`을 건드리지 않는다.
- `flux_frame_memory`와 `flux_loan_memory`는 `flux_memory`를 값으로 반환한다. 빈 frame이나 끝난 loan이면 모든 필드가 0이다([gpu.md](gpu.md#메모리-정보)).
- `flux_watch_*`, `flux_channel_open_watched`, `flux_stamp_offset*`, `flux_layout_register`, `flux_arena_scope_*`, `flux_frame_trace_channel`, `flux_channel_refused_epoch`, `flux_callback_*`, `flux_join_*`, `flux_subscriber_*`는 flux의 바인딩과 생성 코드가 쓰는 함수다. 안정된 API로 약속하지 않는다.
- `flux_executor_new`는 `futex_waitv`가 없는 Linux 5.16 미만 커널과, seccomp가 그 호출을 막은 곳에서 `FLUX_UNSUPPORTED`를 반환한다([concepts.md](concepts.md#메모리와-컨테이너)).
- `flux_executor_fd`는 `flux_executor_dispatch`가 할 일이 있는 동안 읽기 가능한 파일 디스크립터를 반환한다. 이벤트 루프가 이 값을 poll하고 `flux_executor_dispatch`를 호출하면 `flux_executor_wait_for_work`와 `flux_executor_spin` 없이 콜백이 실행된다. 첫 호출이 helper 스레드 하나를 시작하고, 디스크립터는 executor를 해제할 때 닫힌다.
- 오류는 `flux_status` 반환값과 스레드별 `flux_last_error()`로 알린다. 예외와 panic은 C ABI 경계를 넘지 않는다.
- 채널 하나에서 발행, loan, take, QoS 설정은 한 번에 한 호출만 실행된다. 겹친 호출은 `*_IN_USE`를 받는다. commit은 이 호출들과 겹쳐도 되지만, 한 발행자의 commit 둘은 겹치지 않게 호출한다.
- 접근자는 이 검사를 하지 않으므로, 같은 채널의 다른 호출과 겹치지 않게 호출한다.
- `flux_channel_set_concurrent_publish(ch, true)`를 호출한 발행자에는 위의 세 제약이 없다. 겹친 호출과 접근자는 먼저 온 호출의 반환 시까지 기다리고, 겹친 commit은 차례로 발행된다([concepts.md](concepts.md#스레드)). 다른 스레드가 그 핸들을 사용하기 전에 호출한다. 구독자의 핸들에서는 `FLUX_INVALID_ARGUMENT`를 반환한다. `flux_channel_new`의 핸들처럼 take도 하는 핸들에서는 `flux_channel_take_blocking`이 기다리는 동안 다른 호출이 기다린다.

## trace

`libflux_ffi.so`는 수집기(uprobe, `LD_PRELOAD`, LTTng)가 이름으로 연결하는 빈 함수 `flux_trace_*`를 export한다. 연결된 수집기가 없으면 비용은 이벤트당 0.7~2.6 ns였다(Jetson AGX Orin, JetPack 7.2(L4T R39.2.1), 2026-10-08 측정). 이벤트 이름, 인자, 상수는 설치 헤더 `flux/trace.h`에 선언되어 있고, 계약 버전은 `flux_trace_contract_3`이다. 수집기는 이 심볼을 export하는 라이브러리에만 연결한다. 인자의 이름이나 뜻이 바뀌면 번호가 오른다. 상수에는 값이 더해질 수 있으므로 모르는 값을 오류로 다루지 않는다. 지운 값의 번호는 다시 쓰지 않는다.

- `commit`, `take`의 `stamp`는 메시지 최상위 `std_msgs/Header`의 `header.stamp`를 나노초로 바꾼 값(`sec * 10^9 + nanosec`)이다. Header가 없는 타입과 타입 없는 채널은 0이다. ROS 2 trace의 `rmw_publish`처럼 `int64`다.
- `channel`, `endpoint`, executor 인자는 객체의 주소로, 같은 객체의 이벤트를 잇는 데만 쓴다. 객체가 사라지면 같은 주소가 다른 객체에 다시 쓰일 수 있다.
- `ticket`은 발행자의 commit 순번이고 세그먼트(발행자 시작)마다 1부터 센다.
- `endpoint_init`의 label이 `/`로 시작하면 노드의 이름(fully qualified name)이다.
- `callback_end`의 `delivered`는 콜백이 프레임을 처리했으면 1, 처리할 프레임이 없었으면 0, 프레임의 전달이나 콜백이 실패했으면 -1이다. `callback_start`마다 `callback_end`가 하나 있다.

| 이벤트 | 시점 |
| --- | --- |
| `channel_init` | 채널 생성과 재연결 |
| `claim`, `loan`, `loan_end`, `commit` | 발행 쪽의 슬롯 획득과 발행 |
| `commit_held`, `held_drop` | `commit_after_callback` 발행자의 commit을 콜백이 끝날 때까지 붙잡은 시점과, 붙잡은 프레임을 버린 시점. 버리지 않은 프레임은 콜백이 끝날 때 `commit`이 나온다 |
| `take`, `release`, `refused` | 구독 쪽의 수신, 반납, 거절 |
| `wait`, `wake`, `callback_start`, `callback_end` | executor |
| `callback_input` | `Join`이 콜백을 부르기 직전. 콜백에 넘기는 프레임마다 한 번이고, 인자는 그 프레임의 `take`와 같은 `channel`, `ticket`이다 |
| `endpoint_init` | C++와 Python의 `Publisher`, `Subscription` 생성 |
| `py_gil`, `py_ready` | Python 바인딩의 GIL 재획득과 콜백 직전 |
| `record_drop` | `flux_bag` 녹화기가 bag에 기록하지 못한 프레임 |
| `gpu_wedged` | 복구 불가능한 CUDA 오류로 프로세스의 GPU를 정지 상태로 표시하는 시점 |
