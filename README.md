# flux: ROS 2 노드 사이의 복사 없는 메시지 전달

flux는 같은 호스트의 ROS 2 노드 사이에서 이미지, 포인트 클라우드, 텐서 같은 큰 메시지를 공유 메모리로 전달한다. 기존 `rclcpp`, `rclpy` 노드에서 flux로 보낼 토픽만 지정하고, 나머지 토픽과 rmw는 바꾸지 않는다.

- 발행자와 구독자는 C++, Python, CPU, GPU 어느 조합으로도 연결된다
- 구독 프로세스가 죽으면 발행자가 그 프로세스가 점유하던 슬롯을 회수하고, 발행자가 재시작하면 구독은 새 발행자에 재연결된다

## 성능

8.8 MiB 이미지 한 장이 발행 직전부터 구독자 콜백 진입까지 소요된 시간의 중앙값이다.

| 발행 → 구독 메모리 | C++ → C++ | C++ → Python | Python → Python |
| --- | --- | --- | --- |
| CPU → CPU | 9 μs | 25 μs | 33 μs |
| CPU → GPU | 8 μs | 111 μs | 114 μs |
| GPU → GPU | 9 μs | 109 μs | 106 μs |

Jetson AGX Thor에서 1920×1200 4채널 이미지를 30 Hz로 1000번 발행해 측정했다. 모든 코어에 60% 부하가 있었고, 발행자와 구독자는 `SCHED_FIFO` 80이었다.

## 구독자가 받는 것

| 구독자 | 받는 것 |
| --- | --- |
| C++ | 발행자가 쓴 공유 메모리를 필드 이름으로 읽는 `View` |
| Python | 슬롯을 가리키는 NumPy 배열 |
| GPU | `torch.from_dlpack(frame)`으로 얻는 텐서 |

## 지원 환경

| 항목 | 지원 |
| --- | --- |
| OS | Linux 5.16 이상 |
| ROS 2 | Jazzy, Lyrical |
| 언어 | C++17, Python 3(NumPy 1.x, 2.x) |
| GPU(선택) | Jetson Orin과 Thor(JetPack 7.2), VMM과 POSIX fd를 지원하는 외장 GPU |

## 설치

```bash
cd ~/ros2_ws/src
git clone --recurse-submodules <flux 저장소 주소> flux
cd ~/ros2_ws
source /opt/ros/<distro>/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

첫 빌드는 Rust toolchain과 crate를 내려받으므로 네트워크가 필요하다.

## 문서

- 사용법: [C++](docs/cpp.md), [Python](docs/python.md), [메시지](docs/messages.md), [GPU](docs/gpu.md), [bag, bridge, rviz2](docs/ros2_tools.md)
- 동작: [개념](docs/concepts.md), [QoS](docs/qos.md), [복사가 발생하는 시점](docs/copy_model.md)
- 레퍼런스: [API](docs/api.md), [CLI](docs/cli.md), [릴리스 노트](docs/release_notes/unreleased.md)

## 라이선스

MIT. [LICENSE](LICENSE)
