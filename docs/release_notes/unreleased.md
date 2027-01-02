# flux 미출시

다음 릴리스에 들어갈 변경이다. 양식은 [template.md](template.md)를 따른다.

## 미출시

### 기능

<!--
    새 항목은 이슈 번호 순으로 넣는다. 병합 충돌을 줄이기 위해서다.
    이슈가 없는 항목은 번호 없이 맨 뒤에 적는다.
-->

* C++ `Publisher`, `Subscription`, `message_filters::Subscriber`가 `rclcpp::Node`뿐 아니라 노드 interface 접근자를 가진 노드(`rclcpp_lifecycle::LifecycleNode` 등)를 받는다
* 컴포넌트 컨테이너 `flux_components`(`component_container`). 로드한 노드의 콜백 그룹마다 스레드 하나를 생성하고, 컴포넌트의 flux 구독도 처리한다
* C++ flux 구독을 콜백 그룹에 넣으면, 그 그룹을 실행하는 flux executor가 구독도 처리한다. 노드 코드에서 executor를 알 필요가 없다
* C++ `PartitionedExecutor`에 spin 중에도 노드를 추가, 제거 가능하고, 모든 그룹 스레드에서 실행되는 훅을 지정 가능하다. 다른 executor가 이미 실행하는 그룹은 건드리지 않는다
* Python `Executor.add_node()`도 C++처럼 spin 중에 호출 가능하다. 전에는 `flux.UsageError`였다. flux 구독만 실행하던 spin은 그때부터 rclpy executor로 실행된다
* Python `PartitionedExecutor`도 spin 중에 노드를 추가, 제거 가능하다. 전에는 spin 중의 `add_node()`가 `flux.UsageError`였다. `remove_node()`는 노드의 스레드만 멈추고 그룹 스레드는 그대로 둔다. rclpy 콜백 그룹은 노드에 속하지 않기 때문이다
* `flux` 명령의 bash Tab 자동완성. 하위 명령과 이 호스트에 보이는 채널 이름을 채운다
* 외장 GPU에서 CPU와 GPU의 네 조합을 모두 받는다. GPU 메모리 채널의 CPU 구독과 호스트 메모리 채널의 GPU 구독은 구독자가 take마다 한 번 복사한다. GPU 메모리 채널의 `publish(호스트 배열)`은 슬롯으로 복사해 발행한다. 전에는 각각 `MISMATCH`, `INVALID_ARGUMENT`, `WrongDevice`였다
* 개발 모드. 환경 변수 `FLUX_DEV=1`로 시작한 프로세스는 프로토콜상 발생 불가능한 상태(view의 두 번 반납, 슬롯 범위를 벗어난 프레임, 멈춘 GPU)에서 한 줄을 출력하고 `abort()`하고, 반환값으로만 알리던 publish, loan, commit, take의 실패를 발생마다 stderr에 출력한다([qos.md](../qos.md))
* C ABI가 기본값 상수 `FLUX_DEFAULT_SLOT_SIZE`, `FLUX_DEFAULT_SLOT_COUNT`, `FLUX_DEFAULT_TURN_NS`를 내보낸다
* C ABI가 arena와 GPU arena의 위치를 나타내는 값과 GPU arena의 최대 크기를 `FLUX_ARENA_POS`, `FLUX_GPU_ARENA_POS`, `FLUX_MAX_GPU_ARENA_BYTES`로 내보낸다. C++ `flux/wire.hpp`의 같은 상수가 이 값과 다르면 컴파일되지 않는다
* `record_flux`와 `play_flux`가 `ros2 bag record`, `ros2 bag play`의 옵션을 모두 받는다. 인자의 정의, 검사, 변환은 설치된 `ros2bag`의 것이다. bag 나누기(`-b`, `-d`), rosbag2 압축(`--compression-mode`, `--storage-preset-profile zstd_fast`), snapshot, 반복(`-l`), remap, `--start-offset`, `--playback-duration` 등이 flux 채널에도 적용된다. 옵션마다 flux 채널에 적용되는 방식은 [ros2_tools.md](../ros2_tools.md#flux_bag)에 있다
* `ros2 bag convert_to_flux BAG -o OUT --topics ...`가 DDS로 녹화한 bag의 PointCloud2, Image, CompressedImage 토픽을 flux 채널로 바꾼다. `play_flux`로 재생하면 flux 구독자가 받는다([ros2_tools.md](../ros2_tools.md#ros-토픽을-flux-채널로-변환))
* `flux_bag`이 `record_flux`의 `FluxFrame` 만들기를 라이브러리 `flux_bag::flux_bag_frames`(`flux_bag::FrameEncoder`)로 내보낸다. 다른 녹화기도 같은 형식의 bag을 쓴다
* 발행자가 같은 이름의 ROS 2 토픽도 발행 가능하다(C++ `mirror_to_ros()`, Python `mirror_to_ros=True`). ROS 2 구독자가 있는 동안만 변환한다. QoS를 주지 않으면 `flux_bridge`와 같은 규칙과 같은 구현으로 정한다. 그 토픽의 ROS 2 구독자가 요청한 reliability와 durability를 depth 1로 따르고, 더 강한 요청이 나타나면 ROS 2 발행자를 다시 만들며, transient_local이면 발행자의 링에 남은 최근 프레임부터 낸다. C++ `mirror_to_ros(qos)`, Python `mirror_qos`로 준 QoS는 그대로 쓴다. `flux_bridge`는 다른 ROS 2 발행자가 있는 토픽을 중계하지 않고, `echo_flux`·`hz_flux`는 mirror만 있어도 동작한다
* 발행자가 지금 구독하는 프로세스 수를 센다(C++ `subscriber_count()`, Python `subscriber_count`, C `flux_channel_subscriber_count`). 죽은 구독 프로세스는 세지 않는다
* `ros2/flux_wrapper`: flux가 있든 없든 빌드되는 발행·구독 API. 빌드 시와 실행 시 `ENABLE_FLUX=1`이면 flux로, 아니면 ROS 2로 보낸다. flux 어댑터가 있는 모든 메시지 타입(직접 만든 메시지 포함)을 다룬다. `sensor_msgs/Image`와 `PointCloud2`는 필드마다 setter와 접근자가 있고, 다른 타입은 `Loan::set_from(msg)`로 쓰고 `View::without_data()`로 읽는다. 최상위 `uint8[]`·`byte[]` `data`는 두 경로 모두 그 자리에서 쓰고 읽는다
* 슬롯마다 프레임과 함께 commit되는 호스트 메모리(aux)를 사용 가능하다. GPU 메모리 채널에서도 aux는 호스트 메모리라서 GPU 프레임과 stamp 같은 헤더를 한 채널로 보낸다
* `flux_wrapper`가 최상위 `uint8[]`·`byte[]` `data`가 있는 타입을 GPU 메모리째 보내고 받는다(C++ `Device::Cuda`, Python `device="cuda"`). flux가 없으면 호스트로 복사해 ROS 메시지로 보낸다. `Cuda` 구독(Python `device="cuda"`)은 CPU 발행자의 메시지도 GPU 메모리로 받는다. ROS 경로의 메시지는 C++ 구독만 GPU 메모리로 받는다
* `flux_wrapper`의 `sensor_msgs/Image` 발행자가 `<토픽>/compressed`에 JPEG 압축본(`sensor_msgs/CompressedImage`, image_transport compressed 형식)을 함께 발행한다(`PublisherOptions::compressed`, `jpeg_quality`, `jpeg_backend`). 발행 스레드 밖의 스레드가 영상마다 한 번 인코딩하고, CPU(libjpeg-turbo)와 GPU(nvJPEG)를 고른다. 발행자를 고칠 수 없으면 `image_compressor` 노드를 쓴다([ros2_tools.md](../ros2_tools.md#jpeg-압축본)). 받는 쪽은 `Image` 구독의 `SubscriptionOptions::transport = Transport::Compressed`(Python `transport="compressed"`)로 디코딩한 영상을 받는다. 디코더는 `SubscriptionOptions::jpeg_backend`(Python `jpeg_backend=`)로 CPU(libjpeg-turbo)와 GPU(nvJPEG)를 고른다. Python `flux_wrapper`도 `compressed`, `jpeg_quality`, `jpeg_backend`와 `ImageCompressor`를 갖는다. `flux_tools/Image` 디스플레이는 `CompressedImage` 채널도 보여 주고, nvJPEG를 쓸 수 있으면 nvJPEG로 디코딩한다
* `flux_wrapper`의 `sensor_msgs/PointCloud2` 발행자가 `<토픽>/decimated`에 점을 줄인 사본을 함께 발행한다(`PublisherOptions::decimated`, `decimation`, `voxel_size`, `decimation_stride`, Python도 같다). voxel마다 첫 점, 또는 n번째 점마다 하나를 남긴다. 발행자를 고칠 수 없으면 `cloud_decimator` 노드를 쓴다([ros2_tools.md](../ros2_tools.md#pointcloud2-솎기본))
* `flux_wrapper`의 loan이 `false`면 C++ `alloc_data(n)`은 빈 span을, `alloc_buffer(n)`은 `false`인 `Buffer`를 반환한다. Python은 둘 다 `None`이다. 빈 슬롯이 없거나 앞서 쓴 필드나 `data`가 슬롯이나 aux에 들어가지 않은 loan이 그렇다. publish가 보내지 않을 `data`를 쓰지 않게 하기 위해서다
* `record_flux`가 프레임의 aux와 채널의 `aux_size`를 `FluxFrame.meta` 끝에 담고, `play_flux`가 같은 `aux_size`로 발행자를 만들어 aux와 함께 발행한다. `flux_wrapper`의 GPU 이미지 채널도 헤더와 함께 녹화하고 재생한다. aux를 담은 bag은 이전 `flux_bag`이 읽지 못한다
* 구독이 콜백 뒤에도 프레임을 복사 없이 보유 가능하다. C++ `flux::Subscription`의 콜백은 `Frame`를 move해서 보유하고, `flux_wrapper`의 콜백은 `std::shared_ptr<const View<Msg>>`를 받아 보유한다. 보유 가능한 수는 `max_borrow`이고, 슬롯이 그보다 적은 발행자는 거절한다
* 생성된 어댑터의 배열과 메시지 배열은 발행 프로세스의 공유 메모리 arena에 저장된다. 메시지 자신의 문자열은 슬롯의 고정 필드 뒤에 저장된다. `slot_size`를 메시지의 최대 크기에 맞출 필요가 없다. 크기는 `FLUX_ARENA_BYTES`(기본값이자 최대값 16 GiB, 페이지는 사용하는 만큼 예약한다)로 정한다. 프로세스의 모든 발행자가 나눠 쓴다
* 생성된 어댑터 메시지의 숫자 배열 필드를 GPU에서 쓰고 GPU에서 읽는다(C++ `alloc_device__<name>`, `<name>__device()`). 나머지 필드는 호스트 슬롯에 남는다. 외장 GPU에서도 그 발행자의 슬롯은 호스트 메모리이고, 필드는 프로세스마다 GPU마다 하나인 GPU arena에 저장한다. 외장 GPU의 CPU 구독자는 그 프레임을 처음 읽는 시점에 GPU 필드를 복사한다. 반대로 CPU 발행자가 쓴 필드도 GPU 구독자가 `__device()`로 읽고, 외장 GPU에서 arena에 저장된 필드는 그 구독자가 처음 읽는 시점에 복사하고, 통합 GPU에서는 구독 프로세스가 발행자의 arena를 GPU에 등록해 복사 없이 읽는다. Python에서도 같다(생성된 `alloc_device__<name>`, `<name>__device`, DLPack)
* 라이브러리가 만든 버퍼를 복사 없이 필드로 넘긴다(`LD_PRELOAD=libflux_heaphook.so`, C++ `flux::ArenaScope`, Python `flux.arena_scope()`, 생성된 `adopt__<name>`)
* 생성된 ROS 쪽 헤더가 `flux::RosAdapter<pkg::msg::Foo>`로 ROS 타입에서 어댑터를 찾게 하고, 최상위 1바이트 `data` 배열이 있는 메시지에 `data`를 빼고 복사하는 `msg_to_frame_without_data()`, `frame_to_msg_without_data()`를 더한다(Python도 같다). 어댑터에 `kGpuData`(Python `GPU_DATA__`)가 있다. fingerprint는 바뀌지 않는다. `flux_std_adapters/ros.hpp`는 표준 타입의 ROS 쪽 헤더를 모두 include한다

* `Alloc::Slot` 발행자와 GPU 메모리 채널이 `slot_size`를 0으로 두면, 슬롯에 들어가지 않는 프레임을 만난 뒤 슬롯을 키운다(`growth`: C++ `flux::Growth`, Python `growth=`, C `FLUX_GROWTH_*`, 기본 `PowerOfTwo`). 그 프레임은 `TOO_LARGE`로 실패하고, 그다음 프레임부터 큰 슬롯으로 보낸다. 구독은 따라 옮겨 가고 그 횟수를 센다(`resizes`). 옮기기 전 슬롯에서 받지 않은 프레임은 `lost`에 든다. flux_wrapper 발행자도 `growth`를 받는다. 녹화한 bag은 커진 슬롯을 프레임마다 적고, 재생은 그 크기로 발행자를 다시 만든다. `slot_size`를 준 발행자와 `Static`은 전처럼 고정이다. C의 `flux_publisher_config`는 끝에 `growth`가 늘었고, 이 필드가 없는 크기의 구조체도 받는다

* `record_flux`가 필드를 arena에 저장한 프레임을 녹화한다. arena의 필드를 프레임 안으로 복사한 사본을 bag에 담으므로 `play_flux`와 `convert_flux`는 다른 프레임과 똑같이 읽는다. 그 타입이 설치되어 있어야 한다. GPU arena의 필드는 녹화기가 받은 호스트 사본에서 복사한다
* `flux_tools`의 rviz2 PointCloud2 디스플레이가 점을 arena에 저장한 프레임을 표시한다
* `flux_bridge`와 ROS 2 mirror가 필드를 arena(GPU arena 포함)에 저장한 프레임을 중계한다. view를 보유한 동안 arena의 필드까지 사본에 복사한 뒤 CDR로 바꾼다
* `data`를 payload로, `data`를 비운 프레임을 aux로 보내는 GPU 메모리 채널(`flux::gpu::fingerprint`)을 `flux_bridge`, ROS 2 mirror, `convert_flux`, rviz2 디스플레이가 그 메시지 타입으로 읽는다. `flux_wrapper`의 `Cuda` 발행자가 이 형식으로 바뀌어 필드의 상한(`frame_id` 256 B 등)이 aux 4096 B 하나가 되었고, `mirror_to_ros`가 동작한다
* loan에 호스트 메모리를 복사하고 프레임을 호스트 메모리로 복사한다(C `flux_loan_copy_from`, `flux_frame_copy_to`, C++ `Loan::copy_from`, `Frame::copy_to`, Python `Loan.copy_from`, `Frame.copy_to_host`). GPU 메모리 슬롯이면 채널 스트림에서 복사한다. Python `flux_wrapper`의 `device="cuda"` 발행자가 `publish(msg)`로 보내고, GPU 메모리 프레임의 `to_msg()`가 동작한다. 전에는 각각 외장 GPU에서 `False`, `RuntimeError`였다
* C++ `PublisherOptions`, `SubscriptionOptions`와 `flux::create_publisher`, `flux::create_subscription`. 옵션은 rclcpp처럼 구조체 필드로 채운다. 인자 순서는 rclcpp를 따르고 flux에만 있는 `fingerprint`는 맨 뒤에 둔다.
* Python `flux.create_publisher`, `flux.create_subscription`. 인자 순서는 C++ `flux::create_publisher`, `flux::create_subscription`과 같다.
* Python `flux_wrapper.create_publisher(node, msg_type, topic, qos, **options)`, `flux_wrapper.create_subscription(node, msg_type, topic, callback, qos, **options)`. `create_publisher`의 인자 순서는 C++ `flux_wrapper::create_publisher`와 같고, `create_subscription`은 rclpy와 생성자 `flux_wrapper.Subscription`의 순서다.
* 발행자가 가변 길이 필드를 둘 곳을 고른다(C++ `PublisherOptions::alloc`, Python `alloc="arena"|"slot"`, C `flux_publisher_config`와 `flux_channel_create_config`). 기본은 지금처럼 arena다. `Slot`은 모든 필드를 슬롯 안에 두고, 슬롯에 들어가지 않는 프레임은 거절한다. `Slot` 발행자는 크기와 개수를 주지 않으면 4 MiB 슬롯 12개로 시작하고, `max_slot_size`(기본 16 MiB)와 `max_slot_count`(기본 16)를 넘는 설정은 생성에서 거절한다
* `Alloc::Slot` 발행자와 GPU 메모리 채널이 첫 구독자가 붙을 때 슬롯을 잡도록 고른다(C++·`flux_wrapper` `PublisherOptions::alloc_on_subscriber`, Python `alloc_on_subscriber=True`, C `flux_publisher_config::alloc_on_subscriber`). 구독자 없는 토픽에 메모리를 쓰지 않고, 그 전의 publish는 실패한다
* `flux_wrapper`의 발행자가 `alloc`을 받는다(C++ `PublisherOptions::alloc`, Python `alloc="slot"`). `flux_wrapper::create_publisher`, `flux_wrapper::create_subscription`을 더했다
* 콜백이 끝난 뒤 발행: C++ `PublisherOptions::commit_after_callback`, Python `Publisher(commit_after_callback=True)`를 켜면 flux executor가 실행하는 콜백 안의 발행을 그 콜백이 반환할 때 만든 순서대로 발행하고, 콜백이 예외를 던지면 발행하지 않는다. 슬롯이 모자라면 그 콜백이 붙잡은 가장 오래된 프레임을 버린다. flux가 실행하지 않는 콜백은 C++ `flux::CallbackScope`, Python `flux.callback_scope`로 범위를 연다([cpp.md](../cpp.md#콜백이-끝난-뒤-발행))
* trace 이벤트 `commit_held`, `held_drop`을 더했다. 콜백이 끝날 때까지 붙잡은 commit과, 콜백이 실패했거나 슬롯이 모자라 버린 프레임을 알린다. 계약 번호는 3 그대로다([api.md](../api.md#trace))
* trace 이벤트 `commit`을 구독자를 깨우기 전에 낸다. 전에는 깨운 뒤에 내서 구독자의 `take`가 `commit`보다 먼저 기록될 수 있었다
* trace 이벤트 `callback_input`을 더했다. `Join`이 콜백에 넘기는 프레임을 하나씩 알린다. 계약 번호는 3 그대로다([api.md](../api.md#trace))
* `Join`: 콜백 없이 만든 구독 여러 개에 콜백 하나를 붙여, 모든 입력에 프레임이 있을 때 입력마다 하나씩 넘긴다. `JoinOptions`의 `latest`로 따로 준 입력은 소비하지 않고 가장 새 프레임을 넘긴다. stamp는 비교하지 않는다. C++ `flux::Join(each, callback, options)`는 구독의 레퍼런스 목록과 `JoinOptions`를 받고, Python `flux.Join(each, callback, *, latest=(), key=None, tolerance_sec=0.0, timeout_sec=None)`은 같은 옵션을 이름 인자로 받는다(시간은 초). 콜백은 두 언어 모두 프레임의 목록 하나를 받는다([cpp.md](../cpp.md#join), [python.md](../python.md#join))
* `Join`이 stamp나 순번이 가까운 프레임끼리 짝을 짓는다(C++ `JoinOptions`의 `key`, `tolerance`, `timeout`, Python `key`, `tolerance_sec`, `timeout_sec`). 빠진 프레임은 시간 제한까지만 기다리고, 발행자가 없는 입력은 기다리지 않으며, 온 프레임만으로 콜백을 실행한다([cpp.md](../cpp.md#번호로-짝짓기))
* C ABI의 `flux_source`에 선택 항목 `due`가 있다. 프레임이 없어도 `deliver_one`을 호출할 시각이다
* 한 브랜치가 ROS 2 Jazzy와 Lyrical을 같은 기능으로 지원한다. Lyrical의 C++ 메시지에서 `uint8[]`은 `rosidl::Buffer`이고, `flux_wrapper`는 이것을 CPU 바이트 배열로만 다룬다([ros2_tools.md](../ros2_tools.md#메시지-타입)). `record_flux`, `play_flux`의 옵션은 설치된 rosbag2의 것이라 배포판마다 다르다([ros2_tools.md](../ros2_tools.md#flux_bag))
* `Join`이 실행한 세트, 시간 제한으로 실행한 세트, 발행자가 없어 뺀 입력, 늦어서 버린 프레임, `key`가 번호를 주지 않은 프레임을 센다(C++ `Join::stats()`, Python 속성 `Join.stats`). executor가 실행하는 중에도 어느 스레드에서든 읽는다([cpp.md](../cpp.md#실행-기록), [python.md](../python.md#실행-기록))
* 프레임이 header의 stamp를 준다(C++ `Frame::stamp_ns()`, Python 속성 `Frame.stamp_ns`, C `flux_frame_stamp_ns`). header가 없는 타입과 음수 stamp는 없음이다
* executor가 flux 구독, `Join`, flux message_filters 입력의 콜백 대신 훅을 부른다(C++ `Executor::on_callback(hook)`, `PartitionedExecutor::on_callback(group, hook)`과 모든 그룹용 `on_callback(make)`, `ComponentManager::callback_hook(node, group)`, Python `Executor.on_callback(hook)`, `PartitionedExecutor.on_callback(group, hook)`). 훅은 콜백이 받는 프레임과 그중 끝의 몇 개가 `Join`의 `latest` 입력인지(C++ `hook(frames, count, latest, run)`, Python `hook(frames, latest, run)`)를 보고 `run()`으로 콜백을 실행한다. `run()`은 훅을 부른 스레드에서 훅이 실행되는 동안만 부르고, 그 밖의 호출은 C++ `std::logic_error`, Python `flux.UsageError`다. 콜백마다 할 일을 노드 코드 밖에서 정하는 위치다. ROS 콜백은 거치지 않는다([cpp.md](../cpp.md#콜백-감싸기), [python.md](../python.md#콜백-감싸기))
* `flux_bridge`의 relay가 DDS 발행자의 QoS를 그 토픽의 ROS 2 구독자에 맞춘다. 구독자 중 하나라도 reliable을 요청하면 reliable로, transient_local을 요청하면 transient_local로 발행한다. 그래서 기본 QoS(reliable)로 만든 ROS 2 노드도 옵션 없이 받는다. 전에는 언제나 best-effort, volatile이라 Fast DDS와 CycloneDDS에서 그런 노드가 받지 못했다. 더 강한 QoS를 요청하는 구독자가 나타나면 다음 poll에서 relay를 다시 만들고, 구독자가 남아 있는 동안에는 QoS를 낮추지 않는다. transient_local relay는 flux 발행자의 링에 남은 최근 프레임부터 중계하므로, relay가 생기기 전에 한 번 발행한 프레임(지도 등)도 나중에 들어온 transient_local 구독자가 받는다. QoS는 `--qos-reliability {auto,best_effort,reliable}`, `--qos-durability {auto,volatile,transient_local}`(기본 `auto`), `--qos-depth N`(1부터 1000, 기본 1)으로 정한다([ros2_tools.md](../ros2_tools.md#dds-qos))
* 일이 없는 executor 스레드가 100 ms마다 깨지 않는다. C++ `flux::Executor`와 `PartitionedExecutor`의 그룹 스레드는 spin 중에 더한 노드, 그룹, 엔티티를 rclcpp가 알릴 때 바로 찾는다(전에는 100 ms 안). 취소했다가 `reset()`한 ROS timer도 바로 실행된다. 붙은 flux 구독이 있는 스레드는 발행자 재시작을 보려고 여전히 100 ms마다 깬다. Python `PartitionedExecutor`의 노드 스레드와 flux 스레드도 깨지 않고, rclpy 노드를 넣은 `flux.Executor`는 1초마다 깬다. 발행자가 한 번도 없었던 구독이 다른 layout의 발행자를 찾는 간격은 1초다(전에는 100 ms)
* 생성된 Python `frame_to_msg()`가 숫자 배열 필드를 한 번만 복사한다. 전에는 세 번 복사했다. 9.2 MB `sensor_msgs/Image`의 변환 시간이 약 1/3이 되었다
* 발행자의 동시 발행: 여러 스레드가 한 발행자에서 동시에 발행, loan, commit한다. C++ `PublisherOptions::concurrent_publish`와 Python `concurrent_publish`는 기본으로 활성화되어 있고, C ABI는 `flux_channel_set_concurrent_publish`로 활성화한다. 겹친 호출은 `InUse` 대신 우선순위 상속으로 기다리고, 프레임은 commit한 순서대로 발행된다. 비활성화한 발행자에서 나중에 시작한 commit이 먼저 끝나면 개발 모드가 알린다([concepts.md](../concepts.md#스레드))
* 이벤트 루프가 executor를 실행한다: Python `flux.Executor.fileno()`와 `spin_some()`으로 asyncio 루프가 flux 콜백을 실행한다(`loop.add_reader(ex, ex.spin_some)`). C는 `flux_executor_fd`와 `flux_executor_dispatch`다 (#2)
* Python `flux_wrapper`의 ROS 경로가 `device="cuda"`를 지원한다. CUDA Python(`cuda.bindings`)을 import 가능한 경우 발행자의 `alloc_buffer(n)`이 GPU 버퍼를 제공하고, 구독의 `device_data`가 수신한 `data`의 GPU 복사본이다. 전에는 경고를 남기고 `"cpu"`로 바뀌었다 (#3)
* 프레임과 loan의 메모리 종류, GPU 번호, CPU 주소, GPU 주소, 크기를 한 번에 얻는다(C++ `Frame::memory()`, `Loan::memory()`, Python 속성 `Frame.memory`, `Loan.memory`, C `flux_frame_memory`, `flux_loan_memory`). 종류는 DLPack의 번호이고, 통합 GPU의 슬롯은 CUDA host(3)다([gpu.md](../gpu.md#메모리-정보)) (#15)

### 버그 수정

* `libflux_heaphook.so`를 preload한 프로세스에서 fork한 자식이 arena 버퍼를 `realloc()`하면, 내용이 복사되지 않은 블록을 성공으로 받았다. 이제 `NULL`을 반환하고 버퍼는 그대로 남는다 (#9)
* `Lock` 발행자를 생성할 때 arena의 잠금이 불가능하면 생성이 오류를 낸다. 전에는 생성이 성공하고, 그 뒤 잠금을 요청하지 않은 발행자까지 배열을 발행하지 못했다 (#23)
* `libflux_heaphook.so`를 preload한 프로세스가 arena scope 안에서 2^64에 가까운 크기를 할당하면 16 B 블록을 받았다. 이제 glibc처럼 `NULL`을 반환한다 (#36)
* `libflux_ffi.so`는 `dlclose`로 메모리에서 내려가지 않는다(`-z nodelete`). flux의 내부 스레드가 프로세스 종료 시까지 실행되기 때문이다
* `libflux_heaphook.so`가 arena에 처음 연결되는 순간에 다른 스레드가 `free()`를 호출하면, ARM에서 glibc의 메모리를 arena의 것으로 판별할 가능성이 있었다. 연결이 끝난 뒤에만 arena의 범위와 비교한다
* trace에서 실패한 콜백의 `callback_end`가 없었다. 이제 `delivered` -1로 발생한다. 시작과 끝을 짝짓는 도구가 그 뒤의 콜백을 잘못 짝짓지 않는다
* 슬롯 크기가 바뀌면 발행자의 `dropped()`가 0부터 다시 세었다. 이제 이어서 센다
* 완료 신호의 제한 시간을 넘긴 commit의 GPU 작업이 나중에 실패하면 `fence_failed`가 2 늘어났다. 이제 1 늘어난다
* 다른 사용자가 만든 채널을 열면 오류가 `Permission denied`뿐이었다. 이제 그 채널의 소유자 uid를 알린다
* 정리 없이 종료된 엔드포인트의 자리를 다른 엔드포인트가 넘겨받는 동안 채널 목록에 종료된 엔드포인트가 한 번 표시되었다. 이제 표시되지 않는다
* 발행자가 재시작한 뒤 새 발행자가 구독자를 거절하면, 새 발행자가 실행 중인데도 `orphaned()`가 참이 되는 경우가 있었다. 이제 거절한 발행자가 실행 중인 동안은 거짓이고, 그 발행자도 종료되면 참이 된다
* 번호로 짝짓는 `Join`에서 발행자가 모두 종료된 뒤 한 입력의 발행자만 번호를 처음부터 다시 발행하면, 그 번호가 마지막 세트의 번호를 넘기 전까지 프레임이 모두 늦은 프레임으로 버려졌다. 이제 자기 입력의 이전 번호보다 작은 번호가 오면 나머지 입력의 발행자를 확인하고, 발행자가 없으면 새 번호로 짝을 짓는다
* Python `Executor.spin_until_future_complete(future, timeout_sec=0)`이 노드가 있으면 준비된 콜백을 하나도 실행하지 않았다. 이제 C++와 rclpy처럼 준비된 일을 한 번 처리한 뒤에 시간 제한을 본다
* Python `Executor.spin_until_future_complete()`에 이미 완료된 future를 주면, 노드가 있을 때 그 전에 호출한 `cancel()`을 지웠다. 이제 C++처럼 spin하지 않고 반환하고, `cancel()`은 다음 spin을 끝낸다
* Python `flux_wrapper.Executor.cancel()`이 ROS 경로에서 rclpy executor를 shutdown해서, 그 뒤의 `spin()`은 노드 없이 바로 끝났고 노드를 추가하기 전에 부르면 `AttributeError`였다. 이제 flux 경로처럼 지금의 spin만 끝내고, spin 전에 호출하면 다음 spin을 끝낸다
* Python `PartitionedExecutor`의 `add()`, `on_thread_start()`, `on_callback()`, `add_sync_group()`이 `spin()`의 시작과 겹치면 거절되지도 그 spin에 반영되지도 않을 수 있었다. 이제 C++처럼 확인과 등록을 spin이 시작할 때 잡는 lock 아래에서 한다
* Python `PartitionedExecutor`의 그룹 스레드가 노드 스레드보다 먼저 시작한다. 전에는 노드 스레드가 먼저 떠서, 노드의 콜백이 쉬지 않고 도는 프로세스에서는 그룹 스레드가 시작하지 못한 채 몇 초에서 20초까지 밀렸고 그동안 온 프레임을 놓쳤다. Fast DDS에서 일어났다.
* 한 발행자의 loan 둘을 두 스레드가 동시에 commit하고 먼저 시작한 commit이 나중에 끝나면, 나중 프레임이 다음 commit까지 어느 구독자에게도 보이지 않았다. 마지막 프레임이면 끝내 전달되지 않았다. 이제 commit이 끝나는 순서와 상관없이 가장 새 프레임이 보인다
* 발행자가 재시작한 직후, 바로 앞의 take에서 프레임을 받은 구독자의 첫 take가 옛 발행자를 읽어 빈 결과를 냈다. `take_blocking`은 이미 와 있는 프레임을 두고 약 100 ms를 기다렸고, executor는 다음 tick에서야 새 발행자를 따라갔다. 이제 take마다 재시작을 확인한다
* GPU 경로의 endpoint 소켓을 정리하는 sweep이, 죽은 발행자의 세그먼트 inode 번호를 다시 받아 같은 이름을 갖게 된 새 발행자의 endpoint를 지울 수 있었다. 그러면 그 채널의 구독자는 GPU 메모리를 받지 못했다. 이제 sweep은 endpoint를 자기 이름으로 옮긴 뒤 판정하고, 살아 있으면 되돌린다
* GPU arena가 32 MiB 조각 둘 이상을 한 번에 늘리다가 중간 조각에서 GPU 메모리가 모자라면, 그 뒤의 할당이 모두 실패했다. 앞 조각은 연결됐는데 할당기는 연결되지 않은 것으로 저장했고, 다음 할당이 그 조각을 다시 연결하려 했기 때문이다. 메모리가 다시 넉넉해져도 프로세스를 다시 띄울 때까지 GPU arena가 늘지 않았다. 이제 할당기는 조각 하나를 연결할 때마다 저장하고, 다음 할당은 실패한 조각부터 연결한다
* GPU 필드를 복사하는 구독자(외장 GPU의 구독자, GPU arena를 읽는 CPU 구독자)가 복사 버퍼를 만들다 메모리가 모자라 한 번 실패하면, 그 뒤 같은 슬롯에 온 더 작은 frame은 버퍼 없이 복사를 시도해 GPU 필드를 잃었다. 버퍼는 지웠는데 버퍼 크기는 이전 값으로 남았기 때문이다. 이제 실패하면 크기도 0으로 저장하고, 다음 frame이 버퍼를 다시 만든다
* Python에서 생성된 View의 장치 필드(`<필드>__device`)를 `torch.from_dlpack`으로 받으면, flux가 torch의 스트림을 무시했다. 그래서 torch 작업이 끝나기 전에 슬롯이 돌아가 다음 frame에 덮일 수 있었다. 이제 `Frame.__dlpack__`처럼 해제가 그 스트림을 기다린다. `Frame`과 필드 모두, 소비자 스트림의 다음 작업이 take의 복사 뒤에 돌도록 순서도 건다
* Python에서 한 `Frame`을 두 스레드가 쓰는 동안, 한 스레드의 `copy_to_host`와 다른 스레드의 `release()`가 겹치면 해제된 메모리를 읽거나 두 번 해제할 수 있었다. 이제 복사는 frame을 붙잡은 채 돌고, 해제는 그 복사가 끝난 뒤에 된다. 한 `Loan`에 두 스레드가 동시에 `commit`, `abort`, `copy_from`을 부르면 나중 호출은 `flux.UsageError`다
* Python에서 프레임을 `bytes(frame)`이나 numpy로 복사해 두었다가 나중에 생성된 `View`로 읽으면, arena에 있던 필드가 그사이 다른 프레임이 쓴 값으로 나왔다. 복사본에는 arena의 위치만 있기 때문이다. 이제 그 필드를 읽으면 `flux.wire.WireError`다. 프레임을 해제한 뒤에도 읽으려면 `View.copy__()`로 복사한다
* Python Builder의 장치 필드(`alloc_device__<필드>`)를 torch가 자기 스트림에서 쓰면, `commit__()`이 그 쓰기를 기다리지 않아 덜 쓴 프레임이 발행될 수 있었다. 이제 `Loan`을 넘길 때처럼 그 스트림을 기다린다

* flux 컨테이너(`flux_components`의 `component_container`)에 다른 ABI의 flux로 빌드한 컴포넌트를 올리면, ABI 검사가 컨테이너의 값으로 비교되어 통과했다. 이제 컴포넌트가 자기 헤더의 값으로 검사해 `flux::Error`(`Status::Mismatch`)로 거절된다

* `FLUX_ARENA_BYTES`에 숫자가 아닌 값(`16G` 등)을 주면 arena가 아무 말 없이 꺼졌다. 이제 메시지를 남기고 기본값을 쓴다. seccomp가 `futex_waitv`를 막아 executor 생성이 실패할 때, 오류가 그 호출을 profile에서 허용하라고 알려 준다

* Python `Builder`가 빈 슬롯이 없을 때(`NullWriter`) `adopt__<name>`에서 `AttributeError`를 냈다. 이제 쓰지 않고 `False`를 돌려준다
* Python에서 flux가 스스로 배열이 GPU에 있는지 볼 때 `Frame`의 `__cuda_array_interface__`를 읽어, 그 frame의 슬롯을 `Frame` 객체가 사라질 때까지 붙잡았다

<!--
    새 항목은 이슈 번호 순으로 넣는다.
-->

* `record_flux`가 inotify 감시 한도가 다 찬 호스트에서 시작하지 못했다. inotify를 제거하고 채널 목록을 `--poll` 간격(기본 0.1 s)마다 읽는다
* `PartitionedExecutor`의 `on_thread_start` 훅이 정한 스레드 이름이 기본 이름 `flux-g<N>`으로 덮어써질 가능성이 있었다
* GPU 메모리 채널에서 loan의 스트림에 작업을 올린 뒤 abort하고 곧 발행자를 지우면, 그 작업이 해제된 GPU 메모리에 써서 프로세스의 CUDA context가 망가졌다(`CUDA_ERROR_ILLEGAL_ADDRESS`). 그 뒤의 CUDA 호출은 모두 실패했다. 이제 채널을 지우기 전에 스트림의 작업이 끝나기를 기다린다
* `play_flux --clock`이 마지막 ROS 메시지를 재생한 뒤 남은 flux 프레임을 재생하는 동안 `/clock`을 발행하지 않았다. flux 채널만 있는 bag에서는 `/clock`이 아예 나오지 않았다. rosbag2 0.33.4(Lyrical)의 player가 마지막 ROS 메시지 뒤에 `/clock`을 멈추기 때문이다. 이제 `/clock`을 `play_flux`가 재생이 끝날 때까지 직접 발행한다. pause 상태에서 play_next로 flux 프레임을 하나씩 보낼 때도 `/clock`이 그 프레임의 시각으로 옮겨 간다
* `rmw_zenoh_cpp`에서 `flux_bag`의 실행 파일 `record`, `play`가 옵션 파일을 읽지 못하면 exit 2로 끝나지 않고 abort했다
* Python `PartitionedExecutor`에서 노드 스레드의 콜백이 쉬지 않고 GIL을 쥐면, flux 구독 스레드가 콜백을 마친 프레임을 반납하려고 GIL을 다시 기다리는 동안 굶어 프레임 대부분을 놓쳤다(10 ms 간격 100개 중 10~37개). flux 구독 스레드가 GIL을 다시 얻지 못했기 때문이다. 이제 flux 코드에서 GIL을 기다리는 스레드가 있으면, 노드 스레드가 rclpy 콜백을 하나 실행할 때마다 그 스레드에 GIL을 넘긴다
* `record_flux`와 `play_flux`가 설치된 rosbag2에 없는 옵션을 줄인 이름으로 다른 옵션에 붙이거나(Lyrical `play_flux --storage`가 `--storage-config-file`이 됐다), 그 값을 bag 경로로 읽어 `Bag path ... does not exist`로 거절했다(Jazzy `play_flux --actions /a BAG`). 이제 옵션은 이름 전체로만 받고, 없는 옵션은 그 이름을 대며 거절한다
* Python `take_blocking`에 음수 timeout을 주면 기다리지 않고 바로 `None`을 반환했다. 이제 rclpy와 문서대로 `None`처럼 끝없이 기다린다
* Python에서 executor가 처리하는 구독의 take, 두 스레드가 한 구독을 동시에 쓰는 경우, fork한 자식의 take, spin 중의 C++ executor 호출이 `flux.Error`가 아닌 `RuntimeError`를 던졌다. 이제 `flux.UsageError`(`flux.Error`이자 `RuntimeError`)다
* GPU 구독이 지연 해제(`ReleaseMode::Deferred`)나 시간 제한을 넘긴 해제를 남긴 채 사라지고 같은 프로세스의 다른 구독이 그 토픽에 남아 있으면, 그 슬롯이 발행자에게 돌아오지 않았다. 이제 GPU 작업이 끝나면 슬롯이 반납된다. 실패한 GPU 작업의 슬롯은 전과 같이 반납되지 않는다
* `PartitionedExecutor::remove_node()`(C++, Python)를 `spin()`이 끝나는 중에 호출하면, 그 노드의 콜백이 실행 중인데 반환했다. 컴포넌트 컨테이너에서 unload가 종료와 겹치면 콜백이 실행 중인 노드가 소멸할 가능성이 있었다. 이제 그 노드의 스레드가 끝난 뒤 반환한다
* Python `flux_wrapper` 구독에 `KEEP_ALL` QoS를 주면 flux 경로에서 depth 10으로 받았다. 이제 C++처럼 `flux.InvalidArgument`로 거절한다. ROS 경로는 그대로 받는다
* 한 스레드가 프로세스의 첫 구독, 첫 고정 슬롯 발행자, 첫 arena를 만드는 중에 다른 스레드가 `fork()`하면, 자식이 처음 채널을 열 때 끝나지 않는 대기에 들어갔다. 이제 그 자식은 기다리지 않고, 부모가 만들던 reaper, filler, arena 없이 동작한다. arena를 만든 프로세스는 그 시점부터 `flux-filler` 스레드를 가진다
* Python `flux_wrapper` 구독이 flux 경로에서 TRANSIENT_LOCAL을 적용하지 않았다. 발행 뒤에 만든 구독은 이미 발행된 프레임을 받지 못했다. 이제 C++처럼 연결 시점에 링에 남아 있는 프레임을 depth개까지 먼저 받는다
* C++ `flux::Executor`가 spin 시작 전에 clock 변경으로 due가 된 ROS time timer를, 다음 clock 변경이나 다른 ROS 사건이 올 시까지 실행하지 않았다. 이제 spin이 그 timer를 받는 시점에 실행한다. Lyrical에서 발생했고, Jazzy에서는 노드의 `/parameter_events` 메시지가 executor를 깨워서 드러나지 않았다
* 발행자가 덮을 슬롯을 고르는 동안 구독자가 더 오래된 슬롯을 반납하고 다음 프레임을 take하면, 발행자가 그 빈 슬롯 대신 더 새 프레임의 슬롯에 쓸 가능성이 있었다. 그 프레임을 아직 받지 않은 구독자에게는 그 프레임이 전달되지 않았다. 이제 발행자는 점유된 슬롯을 지나 다른 슬롯을 고르기 전에 지나간 슬롯을 다시 확인하고, 빈 슬롯이 있으면 가장 오래된 빈 슬롯부터 다시 찾는다
* 생성된 어댑터가 길이 1인 고정 배열 `T[1]`을 필드 `T`처럼 값 하나로 읽고 썼다. 그래서 C++ ROS 쪽 헤더(`<name>_ros.hpp`)는 rosidl의 `std::array<T, 1>`과 값 사이의 대입이라 컴파일되지 않았고, Python `msg_to_frame()`은 `ValueError`를 던졌고, Python `frame_to_msg()`는 그 필드에 길이 1 배열 대신 값 하나를 저장했다. 이제 `T[1]`은 `T[N]`처럼 C++ `Span`, Python ndarray로 읽고 쓴다([messages.md](../messages.md#접근자-규칙))
* C++ `mirror_to_ros(qos)`에 `KeepAll` QoS를 주면 mirror가 변환이 밀린 프레임을 1개만 기다렸다. Python `mirror_qos`의 `KEEP_ALL`은 그 profile의 depth(rclpy의 기본값 10)만큼 기다렸다. 이제 두 언어 모두 `KEEP_ALL`이면 depth와 상관없이 10개를 기다린다
* `cancel()`(core `stop()`)을 호출해도 그 pass에 밀려 있던 콜백이 최대 63개 더 실행되었다. 20 ms 콜백이면 spin이 1.3초 뒤에 끝났다. 이제 실행 중인 콜백이 반환하면 spin이 끝나고, 남은 프레임은 다음 spin이 처리한다. C++ `flux::Executor`는 밀려 있던 ROS 콜백도 다음 spin에 남긴다. Python `Executor`는 노드를 추가한 경우에도 같다. `PartitionedExecutor`의 스레드는 cancel이 전달된 시점부터 같다
* 다른 레이아웃 버전의 프로세스가 강제 종료되며 남긴 signpost가 있으면, 발행자를 기다리는 구독이 `NotReady` 대신 `Mismatch`를 받았다. 이제 그 signpost를 점유한 프로세스가 없으면 `NotReady`다
* `Alloc::Slot` 발행자와 GPU 메모리 채널에 `max_slot_count`나 `max_slot_size`만 지정하면, flux의 기본값(12개, 4 MiB)이 그 최대를 넘는다는 이유로 생성이 실패했다. 이제 지정하지 않은 값을 최대 이하로 줄인다
* Python `flux_wrapper` 구독이 `device="cuda"` 발행자의 슬롯 수를 확인하지 않아, 슬롯이 `max_borrow`개 이하인 GPU 발행자에도 연결되었다. 이제 C++처럼 거절한다
* C++에서 콜백의 예외를 처리하고 `flux::Executor`의 `spin()`을 다시 호출하면, 이미 도착한 다음 프레임의 콜백을 최대 100 ms 늦게 실행했다. 이제 바로 실행한다. C ABI의 `flux_source.attach`가 오류를 반환한 뒤에는, 발행자가 실행 중이어도 `flux_executor_wait_for_work(ex, -1)`이 새 발행자가 시작될 때까지 반환하지 않았다. 이제 100 ms 안에 반환한다. 또한 `attach`가 오류를 반환한 pass도 다른 source의 프레임을 처리한 뒤 그 오류를 반환한다 (#30)
* 슬롯 크기를 바꾼 발행자가 구독의 다음 take 전에 종료되면, 구독이 발행자의 종료를 알지 못했다. C `flux_channel_orphaned()`가 계속 `false`였고, 구독은 새 발행자가 시작될 때까지 이전 공유 메모리를 매핑하고 있었다. 이제 다음 take부터 100 ms에 한 번까지 확인해 알아챈다 (#32)
* `flux_wrapper`의 ROS 경로에서 한 `Device::Cuda` 발행자의 loan 둘을 동시에 보유하면, 첫 loan의 메시지가 둘째 loan의 `data`로 발행되었다. Python에서 둘째가 더 크면 첫 loan의 publish가 `device_error`였다. 이제 loan마다 GPU 버퍼가 따로 있고, 발행하거나 버린 loan의 버퍼를 다음 loan이 다시 사용한다. 여러 스레드가 이 발행자에서 동시에 발행 가능하고, 발행자가 먼저 없어져도 loan의 버퍼는 유효하다. Python에서 `alloc_buffer(n)`이 반환한 객체는 그 loan을 발행하면 `valid`가 `False`가 된다 (#10)
* arena 배열이 있는 loan을 2^64에 가까운 길이로 commit하면(C++ `Loan::commit(nbytes)`, Python `Loan.commit(nbytes)`, C `flux_loan_commit_len`), 슬롯의 앞부분이 덮인 프레임이 발행되었다. 이제 슬롯보다 긴 다른 길이처럼 `TooLarge`를 반환한다
* 길이나 모양을 지정한 loan에 arena 배열을 할당하면, 그 길이 그대로 commit해도 `TooLarge`였다. 이제 발행된다. 프레임의 길이에는 사용자가 쓴 bytes만 들어간다
* GPU 스트림을 선언하고 타입과 `slot_size`를 지정하지 않은 발행자가 arena 배열이 있는 프레임을 보내면, 프레임이 슬롯보다 커도 슬롯이 커지지 않고 계속 거절되었다. 이제 배열이 없는 프레임처럼 슬롯이 커진다
* 슬롯에 2 GiB 이상을 쓰고 arena 배열도 할당한 프레임에서 GPU 구독이 배열을 빈 값으로 받았다. 이제 배열을 그대로 받는다
* 고정 필드의 크기가 4 GiB에 가까운 타입의 발행자를 `slot_size` 없이 생성하면 작은 슬롯으로 생성되었다. 이제 `InvalidArgument`로 거절한다

### 리팩터링

<!--
    새 항목은 이슈 번호 순으로 넣는다.
-->

* `flux_bridge`, `flux_bag`, `flux_tools`를 `ros2/` 아래로 이동했다
* 동시성 프로토콜을 모델로 검사하는 하니스를 저장소 밖으로 이동했다
* 기본값을 core 한 곳에서 정의하고 C++와 Python이 그 값을 사용한다. 값은 바뀌지 않았다
* 슬롯 크기와 개수의 기본값과 정하는 규칙을 core 한 곳에 모았다. C ABI, C++, Python, `flux_wrapper`는 0을 그대로 넘긴다
* C++ 인자 이름을 Python과 맞췄다: `create_subscription`과 `Subscription`의 `callback`, `message_filters::Subscriber`의 `queue_size`, `faulted(published)`, `gpu::fingerprint(fingerprint)`, `set_fence_timeout(timeout)`. 호출 코드는 바뀌지 않는다

### 작업 흐름

<!--
    빌드, 테스트, 검사, 문서 생성의 변경. 새 항목은 이슈 번호 순으로 넣는다.
-->

* 사용자 문서(`README.md`, `docs/`)를 새로 썼다
* 지원 환경을 테스트한 범위(ROS 2 Jazzy와 Lyrical, JetPack 7.2)로 좁혀 적었다
* `scripts/build_docs.sh`가 rustdoc, Doxygen, pdoc 레퍼런스를 만든다
* 문서의 코드 예제를 테스트(`test_doc_examples`, `flux_wrapper`의 테스트)로 실행한다. pre-commit은 문서의 예제가 테스트의 예제와 같은지 확인한다(`scripts/check_doc_examples.py`)
* `flux_py`의 `test_surface`가 설치된 C++ 헤더와 Python 모듈의 공개 API(이름, 인자 순서, 기본값, enum 값, 구조체 필드)를 비교한다. 두 언어가 같은 호출을 적는 규칙(인자 없이 값을 읽는 C++ 함수는 Python 속성, 생성한 뒤 부르는 C++ 설정 함수와 옵션 구조체는 Python 생성자의 이름 인자, C++ enum은 Python 문자열, C++ 시간은 Python 초 `float`)으로 설명되는 차이는 그대로 받는다. 그 밖의 차이는 이유와 함께 테스트 안의 목록에 두고, 목록에 없는 차이와 더는 없는 차이 모두 실패다
* CMake로 컴파일하는 flux 패키지는 `CMAKE_BUILD_TYPE`이 없으면 `RelWithDebInfo`로 빌드한다. cargo로 빌드하는 패키지는 전부터 release 빌드다. 그래서 옵션 없는 `colcon build`도 최적화된다

### 새 API

<!--
    새 항목은 이슈 번호 순으로 넣는다.
-->

* `flux::NodeRef`
* `flux::Subscription::add_to_callback_group`, `flux::message_filters::Subscriber::add_to_callback_group`
* `flux::PartitionedExecutor::remove_node`, `flux::PartitionedExecutor::on_thread_start(ThreadStart)`
* `flux::RosAdapter`, `flux_wrapper::View::without_data`, Python `flux_wrapper.View.without_data`, `flux_wrapper.Loan.set_from`. `Loan<Image>::set_from`, `Loan<PointCloud2>::set_from`이 공개되었다
* `flux::ComponentManager`, `flux::run_component_container`
* `flux::Publisher::mirror_to_ros`, Python `Publisher(mirror_to_ros=...)`
* aux: C++ `PublisherOptions::aux_size`와 `Publisher::aux_size()`, `Loan::aux`, `Loan::set_aux_len`, `Frame::aux`. Python `Publisher(aux_size=...)`, `Loan.aux`, `Loan.aux_len`, `flux.aux`. C `flux_loan_aux`, `flux_loan_set_aux_len`, `flux_view_aux`, `flux_channel_aux_size`, `FLUX_MAX_AUX_SIZE`
* `flux_wrapper`: `Device`, `PublisherOptions::device`, `SubscriptionOptions::device`, `Buffer`, `Loan<Image>`와 `Loan<PointCloud2>`의 `alloc_buffer`, `View<Image>`와 `View<PointCloud2>`의 `on_device`·`device_ptr`·`size`·`stream`, `Publisher::uses_device`, `Subscription::uses_device`, `Subscription::rejected`. Python `Publisher(device=...)`, `Publisher.uses_device`, `Subscription(device=...)`, `Subscription.uses_device`, `Subscription.rejected`, `Loan.alloc_buffer`, `View.on_device`, `View.device_data`, `View.stream`
* `flux::Subscription::require_publisher_slots`
* C++와 같은 Python API: 속성 `Frame.ticket`, `Frame.publish_ns`, `Subscription`의 `slot_size`, `slot_count`, `aux_size`, `refusal`, 함수 `require_publisher_slots()`. `qos` 자리에 depth 정수를 받는다(C++ `QoS(depth)`와 같다). `flux.message_filters.Subscriber`는 `qos`를 순서로도 받는다
* C++와 같은 Python API: 속성 `ChannelStats.storage_kind`, `Subscription.has_callback`, 함수 `Frame.copy_to(dst, at=0)`, `Executor.remove_node()`, `Executor.spin_until_future_complete(future, timeout_sec=None)`, `PartitionedExecutor.remove_node()`, `PartitionedExecutor.on_thread_start(init)`, `PartitionedExecutor.on_callback(make)`. Python과 같은 C++ API: `flux::ros_type_of`, `QoS::replay(n)`
* 기본 슬롯 크기: C `FLUX_UNTYPED_SLOT_SIZE`, `FLUX_SLOT_STRING_BYTES`. Python `flux.UNTYPED_SLOT_SIZE`, `flux.SLOT_STRING_BYTES`. `flux_wrapper`: `PublisherOptions`의 `slot_size`, `max_slot_size`, `max_slot_count`, Python `Publisher(slot_size=...)`
* GPU 메모리 채널: C++ `flux::gpu::fingerprint`, `Schemas::contains_gpu`, `Schemas::at_gpu`, `Schemas::Type::with_data`. Python `flux.gpu_fingerprint`. C `flux_gpu_fingerprint`, `flux_schemas_find_gpu`, `flux_schema_with_data`
* `flux_wrapper`: `SubscriptionOptions::max_borrow`, `Subscription::HeldCallback`, `View::after`
* 직접 만든 CUDA 스트림을 Python 채널에도 선언한다: `flux.Stream`(`create()`, `from_native(native)`, `native`, `device`, `wait()`), `Publisher(stream=...)`, `Subscription(stream=...)`. Python의 `Publisher.stream`, `Subscription.stream`과 같은 C++ `Publisher::stream()`, `Subscription::stream()`. C `flux_stream_check_channel`
* Python `Loan.resize`. `str(flux.Published)`이 C++ `flux::to_string`과 같은 문자열이다(전에는 `Published.TOO_LARGE` 같은 enum 이름)
* arena: C++ `flux::ArenaScope`, `Loan::heap`, `Frame::heap`, `wire::Heap`, 생성된 `adopt__<name>`, `View::budget__`. Python `flux.arena_scope`, 생성된 `adopt__<name>`, `flux.wire.Reader.budget`. C `flux_heap`, `flux_loan_heap`, `flux_heap_alloc`, `flux_heap_adopt`, `flux_view_heap`, `flux_arena_scope_enter`, `flux_arena_scope_leave`, `FLUX_HEAP_BASE`. 라이브러리 `libflux_heaphook.so`
* GPU arena: C++ `wire::DeviceSpan`, `wire::GpuHeap`, `wire::GpuBlock`, `Writer::alloc_device`, `Reader::device`, `Frame::gpu_heap`, 생성된 `alloc_device__<name>`와 `<name>__device`. C `flux_heap.gpu`, `flux_heap_alloc_device`, `flux_gpu_heap`, `flux_gpu_block`, `flux_view_gpu_heap`, `flux_layout_register`, `FLUX_GPU_HEAP_BASE`, `FLUX_ARENA_UNIT`, `FLUX_GPU_HEAP_POS`. C++ `wire::Ref`, `wire::position`, `wire::wire`. arena 필드를 프레임 안으로 복사: C `flux_schema_inline_arena`, C++ `Schemas::Type::inline_arena`, `flux::in_arena`. Python 생성된 `alloc_device__<name>`와 `<name>__device`, `flux.wire.DeviceSpan`, `flux.wire.Reader.device`, `flux.wire.Writer.alloc_device`

* 소비자 스트림을 frame의 스트림 뒤에 세우기: C `flux_frame_before`, C++ `Frame::before`
* `flux_wrapper::message_filters::Subscriber`와 `Stamped`(C++), `flux_wrapper.message_filters`(Python): flux 경로와 ROS 경로에서 같은 코드로 `message_filters`의 synchronizer에 토픽을 넣는다. Python `flux_wrapper.Subscription(max_borrow=...)`
* Python 생성 `View.copy__()`. C++ `Schemas::Type::inline_arena`가 Frame 대신 프레임 바이트와 arena를 받는 형태
* C++와 같은 Python API(생성 코드와 `flux.wire`): 생성된 `View`의 속성 `size__`, `budget__`, `Builder`의 속성 `ok__`, 메시지 이름의 클래스(C++ struct와 같은 이름 공간)가 갖는 원소 클래스와 `TENSOR_AT__`, `flux.wire.DeviceSpan.size`, `flux.wire.Tensor.strides`(원소 단위, C-contiguous면 빈 tuple). C++ 생성 원소 `Builder`의 `kStride`, `kAlign`
* C++와 같은 Python API(`flux_wrapper`): `Executor.remove_node()`, `Executor.spin_until_future_complete(future, timeout_sec=None)`, `Executor.on_callback(hook)`. Python과 같은 C++ API: `flux_wrapper::Publisher::compressor()`
* 콜백이 끝난 뒤 발행: C++ `PublisherOptions::commit_after_callback`, Python `Publisher(commit_after_callback=...)`, C `flux_channel_set_commit_after_callback`. C++ `flux::CallbackScope`, Python `flux.callback_scope`. Join: C++ `flux::Join`, `flux::Executor::add(Join &)`, `flux::PartitionedExecutor::add(Join &, group)`, Python `flux.Join`. 번호로 짝짓기: C++ `flux::JoinOptions`, `flux::stamp_of`, Python `flux.stamp_of`. C `flux_join_*`(바인딩용). C `flux_source.due`
* C++와 같은 Python API(`flux_wrapper`): `message_filters.Subscriber`의 이름 인자 `max_borrow`, `transport`, `jpeg_backend`
* executor의 디스크립터: Python `Executor.fileno()`, `Executor.spin_some(max_duration_sec=0.0)`. C `flux_executor_fd`

### 호환이 깨지는 변경

<!--
    사용자가 고쳐야 하는 것마다 번호를 매기고, 고치기 전과 후를 코드로 보인다.
-->

1. 공유 메모리 배치 버전이 6에서 13으로, C ABI 버전이 3에서 8로 올랐다. 슬롯에 aux 영역이 생겼고, 배열의 위치를 64-bit로 적고, 배열 정보가 프레임의 끝에서 슬롯 헤더로 이동했고, 헤더에 메모리가 있는 슬롯 수, 구독자 depth의 최대값이 생겼고, 이름에 ROS domain이 들어갔기 때문이다. 버전이 다른 프로세스는 서로의 채널을 찾지 못하므로, 한 호스트의 flux 프로그램을 모두 다시 빌드한다. `libflux_ffi.so.3`에 링크한 바이너리도 다시 빌드한다.
2. C ABI가 바뀌었다. `flux_frame_meta.reserved0[2]`는 `uint16_t aux_len`이 되었다.
   * `flux_channel_create`는 설정을 `flux_publisher_config`로 받는다. 위치 인자 판과 `_create_config`는 없어졌다. 메모리 정책은 `flux_memory_policy` 대신 `FLUX_MEMORY_*` 정수다. 생성자와 `flux_channel_open`, `_open_watched`의 `stamp_offset` 인자는 없어졌다. 라이브러리가 생성 타입이 등록한 값을 fingerprint로 찾는다.
   * `flux_publisher_config`과 `flux_source`의 첫 필드는 `size`다. `flux_publisher_config_default()`로 채우거나 `size = sizeof(...)`로 둔다. `flux_executor_add`는 `flux_source`를 포인터로 받는다.
   * `flux_channel_loan`과 `_loan_typed`는 `bool` 대신 `flux_published`를, `flux_channel_take`와 `_take_blocking`은 `flux_status`(`FLUX_OK`, `FLUX_NO_FRAME`, `FLUX_IN_USE`)를 돌려준다.
   * `flux_published`의 번호가 바뀌었다. `flux_status`와 같은 뜻의 값(`INVALID_ARGUMENT` 1, `IN_USE` 9)은 그 번호를, 나머지는 16부터다. 이름으로 쓰는 코드는 고칠 것이 없다. `flux_status`에 `FLUX_BUFFER_TOO_SMALL`과 `FLUX_NO_FRAME`이 생겼고, 출력 버퍼가 작을 때 `FLUX_INVALID_ARGUMENT` 대신 `FLUX_BUFFER_TOO_SMALL`이다. `flux_schemas_load`는 읽지 못한 디렉터리에 `FLUX_IO`다.
   * 이름: `flux_view`는 `flux_frame`(`flux_view_*`는 `flux_frame_*`, `flux_view_meta`는 `flux_frame_get_meta`), heap은 arena(`flux_heap`은 `flux_arena`, `flux_loan_heap`은 `flux_loan_arena`, `flux_heap_alloc*`·`_adopt`는 `flux_arena_alloc*`·`_adopt`, `flux_gpu_heap`은 `flux_gpu_arena`, `FLUX_HEAP_BASE`, `FLUX_GPU_HEAP_BASE`, `FLUX_GPU_HEAP_POS`는 `FLUX_ARENA_BASE`, `FLUX_GPU_ARENA_BASE`, `FLUX_GPU_ARENA_POS`)가 되었다.
   * frame과 loan 저장소가 128 B에서 256 B가 되었다.
   * 지운 함수: `flux_partitioned_*`, `flux_channel_wait`, `_wake_seq`, `_cursor`, `_misreleased`, `_stream`, `flux_gpu_current_device`.

   ```c
   // 전
   flux_memory_policy mem = {false, false};
   flux_channel_create(name, slot_size, slot_count, max_subscribers, fingerprint, mem, stream,
                       stamp_offset, &ch);
   if (flux_channel_take(ch, &v)) { ... }
   // 후
   flux_publisher_config c = flux_publisher_config_default();
   c.slot_size = slot_size;
   c.slot_count = slot_count;
   flux_channel_create(name, &c, fingerprint, FLUX_MEMORY_DEFAULT, stream, &ch);
   if (flux_channel_take(ch, &v) == FLUX_OK) { ... }
   ```

   C++의 `flux::MemoryPolicy`는 `enum class`(`Default`, `Precommit`, `Lock`)이고, Python은 `memory="default"|"precommit"|"lock"`이다. `flux.MemoryPolicy`는 없어졌다.

3. 채널이 ROS domain(`ROS_DOMAIN_ID`, 없으면 0)마다 따로다. 전에는 domain이 달라도 같은 이름이면 연결되었다. domain이 다른 프로세스끼리 flux로 주고받던 구성은 같은 `ROS_DOMAIN_ID`로 맞춘다. `flux topic list`와 bag, bridge도 자기 domain의 채널만 본다.
4. trace 계약이 2에서 3(`flux_trace_contract_3`)으로 올랐다. `commit`, `take`의 `stamp`가 `header.stamp`의 바이트를 묶은 `uint64`에서 나노초 `int64`가 되었다. 수집기는 계약 3을 찾도록 고친다.

5. C++ `flux::Subscription::Callback`이 `std::function<void(Frame &&)>`가 되었다. `const flux::Frame &`로 받는 콜백은 그대로 동작한다. const 없는 `flux::Frame &`로 받는 콜백은 고친다. `libflux_cpp`에 링크한 바이너리는 다시 빌드한다.

   ```cpp
   // 전
   flux::Subscription sub(*node, "image", flux::kNoSchema, flux::QoS{}, [](flux::Frame & f) {});
   // 후
   auto sub = flux::create_subscription(*node, "image", flux::QoS{}, [](flux::Frame && f) {});
   ```

6. arena가 기본으로 활성화된다. 생성된 어댑터의 배열과 메시지 배열은 크기와 상관없이 arena에 저장된다. 전에는 슬롯에 들어가지 않으면 `commit__()`이 `TooLarge`였다. 메시지 자신의 문자열은 슬롯에 남고, 넘치면 전처럼 `TooLarge`다. `flux_bridge`, ROS 2 mirror, `record_flux`는 그 필드를 프레임 안으로 복사한 사본을 다룬다. 사본을 만들려면 그 타입이 설치되어 있어야 한다. 전처럼 동작하게 하려면 arena를 비활성화한다.

   ```bash
   # 전: 설정 없음
   # 후: 슬롯보다 큰 프레임을 전처럼 TooLarge로
   export FLUX_ARENA_BYTES=0
   ```

7. C++에서 생성된 어댑터 헤더를 포함한 프로세스가 그 타입의 fingerprint로 `Device::Cuda`(또는 `gpu::Stream`)를 선언해 발행자를 만들면, 외장 GPU에서도 슬롯이 호스트 메모리다. 전에는 GPU 메모리 채널이었고, `Builder`는 사용 불가능했지만 원시 loan의 `device_ptr()`은 GPU 주소였다. 이제 그 loan의 `device_ptr()`은 0이다. 원시 GPU loan에는 `kNoSchema`나 생성 타입이 아닌 fingerprint를 쓴다. Python도 생성 모듈을 import한 프로세스에서 같다. 그 타입의 `device="cuda"` 발행자는 `device_backed`가 false이고 `mirror_to_ros=True`를 받는다. 전에는 `flux.Error`였다.

8. 발행자의 `slot_size` 기본값이 0이 되었다(`FLUX_DEFAULT_SLOT_SIZE`, `flux.DEFAULT_SLOT_SIZE`). 생성된 어댑터 타입의 발행자는 그 타입의 크기(고정 필드와 문자열 자리 4096 B를 4 KiB 단위로 올림)를 받는다. 예를 들어 `sensor_msgs/Image`는 8 KiB다. 타입이 없는 발행자는 전처럼 8 MiB(`FLUX_UNTYPED_SLOT_SIZE`)다. arena를 비활성화하고 생성된 어댑터 타입을 기본 슬롯 크기로 발행하던 코드는 배열이 들어가지 않으므로 `slot_size`를 지정한다.

   ```cpp
   // 전: 8 MiB 슬롯
   flux::Publisher pub(*node, "image", Image::kFingerprint);
   // 후: arena 없이 같은 슬롯을 쓰려면
   flux::PublisherOptions options;
   options.slot_size = FLUX_UNTYPED_SLOT_SIZE;
   auto pub = flux::create_publisher(*node, "image", options, Image::kFingerprint);
   ```

9. 발행자의 `slot_count` 기본값이 16에서 0이 되었다(`FLUX_DEFAULT_SLOT_COUNT`, `flux.DEFAULT_SLOT_COUNT`). 0이면 슬롯 크기로 상한을 정한다. 호스트 메모리 슬롯은 256 MiB 안에서 최대 256개다. 발행자는 9개 슬롯에만 메모리를 잡고 시작해, 구독자의 depth가 그보다 크거나 모든 슬롯이 점유되면 상한까지 하나씩 늘린다. 그래서 타입이 없는 8 MiB 발행자는 `/dev/shm`을 72 MiB로 시작해 최대 256 MiB까지 쓴다. GPU 메모리 채널과 `Alloc::Slot` 발행자는 이 규칙 대신 13번의 고정 슬롯 기본값을 쓴다. 늘리는 프레임의 loan은 그 슬롯의 메모리를 잡는 만큼 길어진다(호스트 8 MiB 슬롯에서 약 1.4 ms). `slot_count`를 지정하면 전처럼 그 개수를 처음부터 모두 잡고 늘리지 않는다. `play_flux`는 bag에 개수나 크기가 0으로 기록된 채널을 기본값으로 만들지 않고 건너뛴다.
10. 발행 결과 `WrongDevice`(C `FLUX_PUBLISHED_WRONG_DEVICE`, Python `Published.WRONG_DEVICE`)와 trace 값 `FLUX_TRACE_CLAIM_WRONG_DEVICE`를 지웠다. GPU 메모리 채널의 `publish()`가 호스트 배열을 복사해 발행하게 된 뒤로 돌려주는 경로가 없었다. 다른 값의 번호는 그대로다. 이 값을 다루던 `switch`와 비교는 지운다
11. `record_flux`, `play_flux`의 옵션이 `ros2 bag record`, `ros2 bag play`의 것이 되었다. flux 프레임을 쓰기 전에 모아 두던 녹화기의 큐(`--max-cache-size`, 기본 1 GiB)가 없어졌다. flux 프레임은 ROS 메시지처럼 rosbag2 writer로 바로 가고, `--max-cache-size`는 rosbag2 writer cache의 크기(버퍼 하나당, 기본 100 MiB)다. cache가 차서 버려진 메시지는 rosbag2가 세고, 녹화기는 녹화하는 동안 그 수를 토픽별로 로그에 남긴다. 채널별 종료 로그는 큐에 넣은 수와 큐가 차서 버린 수 대신 rosbag2에 넘긴 수를 남긴다. 녹화기와 재생기의 노드 이름은 `flux_bag_record`, `flux_bag_play`에서 rosbag2와 같은 `rosbag2_recorder`, `rosbag2_player`가 되었다. `-a`는 서비스도 녹화하고, Lyrical에서는 action도 녹화한다. 위치 인자로 준 토픽은 `ros2 bag record`처럼 Jazzy에서는 deprecated 경고를 내고, 위치 인자가 없어진 Lyrical에서는 오류다.

    ```bash
    # 전
    ros2 bag record_flux /cam --max-cache-size 2000000000
    ros2 service call /flux_bag_record/pause rosbag2_interfaces/srv/Pause
    # 후
    ros2 bag record_flux --topics /cam --max-cache-size 1000000000   # 버퍼 두 개, 최대 2 GB
    ros2 service call /rosbag2_recorder/pause rosbag2_interfaces/srv/Pause
    ```

12. trace 값 `FLUX_TRACE_RECORD_CACHE_FULL`을 지웠다. 11의 큐가 없어져 `record_drop`이 이 값을 내는 곳이 없다. 다른 `RECORD_*` 값의 번호는 그대로이고 0은 비워 둔다. 이 값을 다루던 `switch`와 비교는 지운다. 이전 `record_flux`가 기록한 trace에는 0이 남아 있을 수 있다

13. GPU 메모리 채널(C++ `Device::Cuda`나 stream을 준 타입 없는 발행자, `flux_wrapper`의 `Device::Cuda`)의 기본 슬롯이 8 MiB, 최대 32개에서 4 MiB 12개(최대 16개)가 되었다. `flux_wrapper`의 `max_device_data_size`(기본 10 MiB)는 `slot_size`가 되었다. 4 MiB보다 큰 `data`는 `slot_size`를 준다(최대 16 MiB, 더 크면 `max_slot_size`도 준다). 이 채널과 `Alloc::Slot` 발행자는 모든 슬롯이 쓰이고 있으면 슬롯을 더할 때까지 loan이 실패한다. 슬롯은 별도 스레드가 더한다.

    ```cpp
    // 전
    options.max_device_data_size = 10 << 20;
    // 후
    options.slot_size = 10 << 20;
    ```

14. C++ `flux::Publisher`와 `flux::Subscription`의 인자를 순서대로 받던 생성자를 지웠다. 발행자는 `PublisherOptions`, 구독은 `SubscriptionOptions`를 받는 `create_publisher`, `create_subscription`이나 같은 인자의 생성자로 만든다. 인자 순서는 rclcpp를 따라 fingerprint가 맨 뒤에 온다. 콜백 없는 구독은 콜백에 `{}`를 준다. 그 생성자의 기본값이던 `Publisher::kDefaultSlotSize`, `kDefaultSlotCount`, `kDefaultMaxSubscribers`도 지웠다. 같은 값은 `FLUX_DEFAULT_SLOT_SIZE`, `FLUX_DEFAULT_SLOT_COUNT`, `FLUX_DEFAULT_MAX_SUBSCRIBERS`다.

    ```cpp
    // 전
    flux::Publisher pub(*node, "image", Image::kFingerprint, 4096, 4);
    flux::Subscription sub(*node, "image", Image::kFingerprint, flux::QoS(4));
    // 후
    flux::PublisherOptions options;
    options.slot_size = 4096;
    options.slot_count = 4;
    auto pub = flux::create_publisher(*node, "image", options, Image::kFingerprint);
    auto sub =
      flux::create_subscription(*node, "image", flux::QoS(4), {}, {}, Image::kFingerprint);
    ```

15. Python `flux.Publisher`는 `topic` 뒤의 인자를, `flux.Subscription`은 `callback` 뒤의 인자를 이름으로만 받는다. 순서대로 넘기던 코드는 `TypeError`가 난다.

    ```python
    # 전
    pub = flux.Publisher(node, "image", Image.FINGERPRINT__, 4096, 4)
    sub = flux.Subscription(node, "image", None, Image.FINGERPRINT__)
    # 후
    pub = flux.create_publisher(
        node, "image", fingerprint=Image.FINGERPRINT__, slot_size=4096, slot_count=4
    )
    sub = flux.create_subscription(node, "image", None, None, fingerprint=Image.FINGERPRINT__)
    ```

16. C++ API의 이름과 모양을 다른 언어와 맞췄다.
    * `flux::WriteSlot`은 `flux::Loan`, `flux::FrameView`는 `flux::Frame`이 되었다. 두 타입은 `[[nodiscard]]`다.
    * `flux::Status`는 C enum의 별칭에서 `enum class`(`Status::NotReady` 등)가 되었다. `e.status() == FLUX_NOT_READY`는 `e.status() == flux::Status::NotReady`로 고친다.
    * 타입이 있는 `loan`은 shape가 먼저다(`loan({h, w, 3}, DType::U8)`). `take_blocking`은 `std::chrono::nanoseconds`를 받는다. QoS의 `borrow_limit()`은 `max_borrow()`가 되었다.
    * 설정 실패는 모두 `flux::Error`다. 전에는 `std::invalid_argument`, `std::runtime_error`인 곳이 있었다. `spin_some()` 등은 `flux::Error`(`Status::Unsupported`)를 던진다.
    * `take()`와 `take_blocking()`은 발행자의 거절을 던지지 않고 빈 결과와 `refusal()`로 알린다. 남은 예외는 잘못된 사용의 `std::logic_error`뿐이다.
    * `Publisher`는 이동할 수 없다. `Subscription`과 `message_filters::Subscriber`의 `attach()`, `deliver_one()`, `channel()`, `watch()`, `endpoint()`는 executor 전용이라 private이 되었고, `gpu::Stream::raw()`도 private이다. 구독이 붙은 발행자의 슬롯은 새 `slot_size()`, `slot_count()`, `aux_size()`로 읽는다.

    ```cpp
    // 전
    flux::WriteSlot slot = pub->loan(flux::DType::F32, {kPoints, 3});
    flux::FrameView f = sub->take_blocking(100'000'000);
    // 후
    flux::Loan slot = pub->loan({kPoints, 3}, flux::DType::F32);
    flux::Frame f = sub->take_blocking(std::chrono::milliseconds(100));
    ```

17. Python API를 다른 언어와 맞췄다.
    * flux가 던지는 예외의 부모가 `flux.Error`(`Exception`)다. 전에는 `RuntimeError`였다. 잘못된 인자는 `flux.InvalidArgument`(`ValueError`이기도 하다), 상태가 허락하지 않는 호출은 `flux.UsageError`(`RuntimeError`이기도 하다), 스키마가 맞지 않는 읽기와 쓰기는 `flux.WireError`(`ValueError`이기도 하다)다. `except RuntimeError`로 `flux.Error`를 받던 코드는 `except flux.Error`로 고친다.
    * `Executor.stop()`과 `PartitionedExecutor.stop()`, `flux_wrapper.Executor.stop()`은 `cancel()`이 되었다. `take_blocking(timeout_ns=)`은 `take_blocking(timeout_sec=)`(초, `None`이면 무한)이 되었다.
    * `flux.QoS`의 `replay`, `max_borrow`는 이름으로만 받는다. `flux.MemoryPolicy`는 없어지고 `memory="default"|"precommit"|"lock"`이 되었다.
    * 생성된 `View`의 정수, 실수 필드는 numpy 스칼라 대신 Python `int`, `float`다. rclpy 메시지와 같다.
    * 생성된 `Builder`가 내준 배열은 `commit__()` 뒤 읽기 전용이다.

    ```python
    # 전
    frame = sub.take_blocking(100_000_000)
    ex.stop()
    # 후
    frame = sub.take_blocking(0.1)
    ex.cancel()
    ```

18. 생성된 어댑터의 중첩 필드 이름이 `_` 대신 `__`로 이어진다. `pose.position.x`는 `pose_position_x`에서 `pose__position__x`가 되었다(C++ `set__pose__position__x`). 최상위 Header와 Time의 접근자는 그대로다. 메시지 패키지를 다시 빌드해 어댑터를 다시 생성한다. ROS 필드 이름에는 `__`가 올 수 없어, 펼친 이름끼리 겹친다는 이유로 생성을 거절하던 경우가 없어졌다.
    * 생성된 Python 모듈은 import할 때 flux와 어댑터 ABI가 맞는지 확인하고, 다르면 `ImportError`다. 다른 flux로 생성한 모듈이 프레임을 읽다가 깨지는 대신 import에서 멈춘다.
    * `flux.wire`에는 `DeviceSpan`, `Tensor`, `WireError`만 남았다. 생성 코드가 쓰는 `Reader`, `Writer`, `ElemArray`, `NullWriter`는 비공개 모듈로 옮겼다. `WireError`는 `flux.WireError`로도 쓴다.

    ```python
    # 전
    b.pose_position_x = 1.0
    # 후
    b.pose__position__x = 1.0
    ```

19. `flux_wrapper`를 다듬었다.
    * `Device::Host`는 `Device::Cpu`가 되었다(flux 코어와 Python `"cpu"`에 맞춤).
    * `publish()`는 `bool` 대신 `PublishResult`(C++와 Python)를 반환한다. `if (!pub.publish(m))`는 그대로 쓴다. `bool ok = pub.publish(m);`는 `const bool ok = static_cast<bool>(pub.publish(m));`나 `auto r = pub.publish(m);`로 고친다.
    * `View`는 복사할 수 없다. 콜백 뒤에도 쓰려면 `HeldCallback`을 쓴다.
    * `flux_wrapper::PartitionedExecutor` 별칭을 지웠다. flux 빌드에서는 `flux::PartitionedExecutor`를 직접 쓴다.
    * mirror(`mirror_to_ros`)는 발행자에 준 QoS로 발행한다. 전에는 best-effort depth 1이라 기본 QoS(reliable)의 ROS 구독자가 받지 못했다.
    * Python `flux_wrapper.Executor.stop()`은 `cancel()`이 되었다. Python도 C++처럼, 패키지를 flux와 함께 빌드했을 때만 flux 경로를 쓴다.
    * CUDA 없이 빌드해도 `Buffer::stream()`, `View::stream()`, `View::after()`가 있다.

20. `flux topic hz`의 `--window`를 지웠다. 1초마다 출력한다. 같은 이름의 `ros2 topic hz -w`는 메시지 개수를 받아, 같은 옵션 이름이 다른 뜻이었다. 구독 쪽 속도와 간격 통계는 `ros2 topic hz_flux`로 본다.

21. Python CPU 구독도 numpy 배열 대신 `flux.Frame`을 준다. GPU 구독과 같은 타입이다.
    * 배열은 `frame.array`(읽기 전용)다. `np.asarray(frame)`, `bytes(frame)`, `frame.shape`, `frame.dtype`은 그대로 쓴다. `frame[0]`, `frame.sum()`, `frame.copy()` 같은 numpy 연산은 `frame.array`에 한다.
    * `frame.release()`나 `with frame:`으로 슬롯을 일찍 돌려준다. 하지 않으면 전처럼 Frame과 그 배열이 사라질 때 돌려준다.
    * 생성된 `View(frame)`, `flux.aux(frame)`, `frame.aux`는 Frame과 그 배열을 모두 받는다.

22. QoS `max_borrow`의 기본값이 1에서 4가 되었다(C, C++, Python, flux_wrapper). 기본값은 넉넉하게 두고 튜닝할 때 줄인다. flux_wrapper의 기본값은 flux QoS의 기본값을 따른다. flux_wrapper는 발행자 슬롯을 `max_borrow + 1` 이상으로 요구하므로, `slot_count`를 4 이하로 준 발행자는 기본값의 구독에서 거절된다. 전처럼 하나만 쥐려면 1을 준다.

    ```cpp
    // 전
    flux_wrapper::SubscriptionOptions o;  // max_borrow 1
    // 후
    flux_wrapper::SubscriptionOptions o;
    o.max_borrow = 1;
    ```

23. Linux 5.16 이상(`futex_waitv`)을 요구한다. 그보다 오래된 커널에서는 구독마다 대기 스레드를 두는 방식으로 동작했지만, 이제 executor 생성이 `Unsupported`(C `FLUX_UNSUPPORTED`, C++ `flux::Error`, Python `flux.Error`)로 실패하고 메시지가 "Linux 5.16 or later"를 적는다. 환경 변수 `FLUX_DISABLE_FUTEX_WAITV`도 읽지 않는다. 커널 5.15 이하인 JetPack 5와 6의 Jetson Orin은 지원하지 않는다. 커널을 5.16 이상으로 올린다(Jetson은 JetPack 7.2).

24. Python `PartitionedExecutor`가 ROS 엔티티를 Reentrant 그룹에 둔 노드를 C++처럼 거절한다(`flux.InvalidArgument`). 전에는 받아서 그 노드의 스레드 하나로 콜백을 차례로 실행했다. 그러면 같은 그룹의 다른 콜백을 기다리는 콜백은 교착한다. `create_rate()`의 타이머는 그대로 받는다. 그 엔티티는 MutuallyExclusive 그룹에 둔다.

    ```python
    # 전
    group = ReentrantCallbackGroup()
    # 후
    group = MutuallyExclusiveCallbackGroup()
    ```

25. 생성된 Python 원소 클래스의 상수 `STRIDE`, `ALIGN`이 `STRIDE__`, `ALIGN__`가 되었다. 생성 코드에서 필드가 아닌 Python 상수는 모두 `__`로 끝난다(`TYPE_NAME__`, `FINGERPRINT__`와 같다). C++ `kStride`, `kAlign`은 그대로다.

    ```python
    # 전
    stride = PointCloud2.View(frame).fields[0].STRIDE
    # 후
    stride = PointCloud2.View(frame).fields[0].STRIDE__
    ```

26. `flux_wrapper` C++ `ImageCompressor::Options::backend`가 `jpeg_backend`가 되었다. `PublisherOptions`, `SubscriptionOptions`, Python `ImageCompressor`의 인자와 같은 이름이다. `image_compressor` 노드의 파라미터 `backend`는 그대로다. 헤더 안에서만 쓰던 `flux_wrapper::flux_requested()`는 `flux_wrapper::detail`로 옮겼다. flux 경로를 쓰는지는 `use_flux()`로 본다. `use_flux()`는 flux 없이 빌드하면 거짓이다. 생성된 C++ struct가 등록에 쓰는 static `kLayoutRegistered__`, `kStampRegistered__`는 `kLayoutRegistered`, `kStampRegistered`가 되었다.

    ```cpp
    // 전
    flux_wrapper::ImageCompressor::Options o;
    o.backend = flux_wrapper::JpegBackend::Cpu;
    // 후
    flux_wrapper::ImageCompressor::Options o;
    o.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
    ```

27. 생성된 Python `msg_to_frame(m, b)`와 `msg_to_frame_without_data(m, b)`가 `b`를 반환하지 않는다. C++와 같다. 복사와 발행을 따로 적는다.

    ```python
    # 전
    imu_ros.msg_to_frame(m, imu.build__(pub)).commit__()
    # 후
    b = imu.build__(pub)
    imu_ros.msg_to_frame(m, b)
    b.commit__()
    ```

28. 생성된 어댑터에서 길이 1인 고정 배열 `T[1]`의 접근자가 `T[N]`의 것과 같아졌다. C++ `View`는 `Span<const T>`를 반환하고, `Builder`는 `set__<name>(v)` 대신 `Span<T>`를 반환하는 `<name>()`을 갖는다. Python `View`와 `Builder`는 길이 1의 ndarray를 반환한다. 프레임의 배치와 fingerprint는 그대로다.

    ```cpp
    // 전
    b.set__gain(0.5F);
    const float g = v.gain();
    // 후
    b.gain()[0] = 0.5F;
    const float g = v.gain()[0];
    ```

    ```python
    # 전
    b.gain = 0.5
    g = v.gain
    # 후
    b.gain[0] = 0.5
    g = v.gain[0]
    ```

29. 채널에 스레드별 기본 스트림(`cudaStreamPerThread`)을 선언하면 `flux::Error`(`InvalidArgument`)로 거절한다. 전에는 받았고, commit이나 해제를 다른 스레드에서 하면 작업이 끝나기 전에 발행하거나 반납할 가능성이 있었다. 받은 프레임을 읽는 소비자 측 스트림으로는 그대로 받는다.

    ```cpp
    // 전
    options.stream = flux::gpu::Stream::from_native(cudaStreamPerThread);
    // 후
    options.stream = flux::gpu::Stream::create();
    ```

30. C++와 Python의 발행자가 다른 스레드의 호출과 겹친 `loan()`과 `publish()`를 거절하지 않고, 먼저 온 호출의 반환 시까지 기다린다. `flux_wrapper`의 flux 경로 발행자도 같다. 전에는 loan이 비어 있었고 `publish()`가 `Published::InUse`를 반환했다. `InUse`를 확인하고 다시 호출하던 코드는 그 분기가 실행되지 않는다. 전의 동작은 `concurrent_publish`를 비활성화하면 된다. 스레드 하나로만 발행하는 발행자는 비활성화하면 호출마다의 lock 비용이 없다.

    ```cpp
    // 전의 동작
    flux::PublisherOptions options;
    options.concurrent_publish = false;
    ```

    ```python
    # 전의 동작
    pub = flux.create_publisher(node, "image", concurrent_publish=False)
    ```

31. flux bag의 `FluxFrame` 배치가 2가 되었다. 프레임 안의 배열 위치가 바뀌었기 때문이다. `play_flux`와 `convert_flux`는 배치가 0이나 1인 bag을 거절하고 그 번호를 오류로 출력한다. 전에 녹화한 flux bag은 다시 녹화한다.
32. C ABI의 `FLUX_ARENA_BASE`, `FLUX_GPU_ARENA_BASE`, `FLUX_ARENA_UNIT`, `FLUX_ARENA_TRAILER_BYTES`, `FLUX_GPU_ARENA_TRAILER_BYTES`가 없어졌다. 프레임에 arena의 위치를 직접 적는 C 코드는 `FLUX_ARENA_POS`에 `flux_arena_alloc`이 준 offset을 더한 64-bit 값을 적는다.

    ```c
    // 전
    uint32_t pos = FLUX_ARENA_BASE + off / FLUX_ARENA_UNIT;
    // 후
    uint64_t pos = FLUX_ARENA_POS + off;
    ```
